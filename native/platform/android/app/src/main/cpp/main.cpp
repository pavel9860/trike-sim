// Android entry point: window, input, sensors, sound and vibrator around trike::Game.
#include <android_native_app_glue.h>
#include <dlfcn.h>
#include <jni.h>
#include <sys/prctl.h>
#include <sys/sysinfo.h>
#include <sys/system_properties.h>
#include <time.h>

#include <atomic>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <thread>

#include <GLES3/gl3.h>

#include "app/game.h"
#include "attitude.h"
#include "audio_out.h"
#include "egl_window.h"
#include "glue_logic.h"
#include "log.h"
#include "render/renderer.h"

namespace {

using namespace trike;
using namespace trike::plat;

constexpr int kLooperSensor = LOOPER_ID_USER;

// Written by the Java UI thread (nativeSetDisplay), read by the game thread.
struct DisplayInfo {
    std::atomic<int> rotation{1};
    std::atomic<float> refreshHz{60.0f};
    std::atomic<float> dpi{320.0f};
    std::atomic<int> insets[4]{};
    std::atomic<bool> changed{true};
};
DisplayInfo gDisplay;

double monotonic() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

// Calls into TrikeActivity from the game thread.
class JavaBridge {
public:
    void attach(ANativeActivity* a) {
        activity_ = a;
        if (a->vm->AttachCurrentThread(&env_, nullptr) != JNI_OK) {
            env_ = nullptr;
            return;
        }
        jclass c = env_->GetObjectClass(a->clazz);
        vibrate_ = env_->GetMethodID(c, "vibrate", "(II)V");
        exclusion_ = env_->GetMethodID(c, "setGestureExclusion", "([I)V");
        env_->DeleteLocalRef(c);
        if (!vibrate_ || !exclusion_) {
            env_->ExceptionClear();
            LOGE("TrikeActivity methods missing");
            vibrate_ = exclusion_ = nullptr;
        }
    }
    void detach() {
        if (env_) activity_->vm->DetachCurrentThread();
        env_ = nullptr;
    }
    void vibrate(int amplitude, int ms) {
        if (env_ && vibrate_) env_->CallVoidMethod(activity_->clazz, vibrate_, amplitude, ms);
    }
    void setExclusion(const IRect* r, int n) {
        if (!env_ || !exclusion_) return;
        jint v[4 * kMaxExclusionRects];
        for (int i = 0; i < n; ++i) {
            v[4 * i] = r[i].l;
            v[4 * i + 1] = r[i].t;
            v[4 * i + 2] = r[i].r;
            v[4 * i + 3] = r[i].b;
        }
        jintArray a = env_->NewIntArray(4 * n);
        if (!a) return;
        env_->SetIntArrayRegion(a, 0, 4 * n, v);
        env_->CallVoidMethod(activity_->clazz, exclusion_, a);
        env_->DeleteLocalRef(a);
    }

private:
    ANativeActivity* activity_{nullptr};
    JNIEnv* env_{nullptr};
    jmethodID vibrate_{nullptr}, exclusion_{nullptr};
};

// AThermal_* exists from API 30.
class Thermal {
public:
    void open() {
        auto acquire = reinterpret_cast<void* (*)()>(dlsym(RTLD_DEFAULT, "AThermal_acquireManager"));
        get_ = reinterpret_cast<int (*)(void*)>(dlsym(RTLD_DEFAULT, "AThermal_getCurrentThermalStatus"));
        if (acquire && get_) mgr_ = acquire();
    }
    int status() const { return mgr_ ? get_(mgr_) : kThermalNone; }

private:
    void* mgr_{nullptr};
    int (*get_)(void*){nullptr};
};

// Frame time on the display's refresh grid: scheduling noise of the wake-up does not reach the animation.
class FrameClock {
public:
    void reset() { valid_ = false; }
    double tick(double now, double refreshHz) {
        const double period = 1.0 / refreshHz;
        if (!valid_ || std::fabs(now - t_) > 0.25) {
            valid_ = true;
            return t_ = now;
        }
        t_ += std::fmax(0.0, std::round((now - t_) / period)) * period;
        t_ += 0.02 * (now - t_);
        return t_;
    }

private:
    double t_{0.0};
    bool valid_{false};
};

class App {
public:
    explicit App(android_app* a) : app_(a) {}

    void run() {
        app_->userData = this;
        app_->onAppCmd = [](android_app* a, int32_t c) { static_cast<App*>(a->userData)->command(c); };
        app_->onInputEvent = [](android_app* a, AInputEvent* e) { return static_cast<App*>(a->userData)->input(e); };
        prctl(PR_SET_NAME, "trike-game");
        java_.attach(app_->activity);
        thermal_.open();
        attitude_.open(app_->looper, kLooperSensor);
        struct sysinfo si{};
        cfg_.quality = defaultQualityForRam(sysinfo(&si) == 0 ? static_cast<uint64_t>(si.totalram) * si.mem_unit : 0);
        cfg_.dataDir = app_->activity->internalDataPath ? app_->activity->internalDataPath : "";
        cfg_.seed = 1;
        // World generation takes seconds on the first start: worker thread, progress bar here.
        loader_ = std::thread([this] {
            std::string err;
            const bool ok = game_.initSim(cfg_, &err);
            if (!ok) LOGE("simulation start failed: %s", err.c_str());
            loadState_ = ok ? 1 : -1;
        });

        while (!app_->destroyRequested) {
            pollEvents();
            if (!app_->destroyRequested && animating()) drawFrame();
        }
        stop();
    }

private:
    bool animating() const { return resumed_ && egl_.ready(); }

    // Everything pending; blocks while there is nothing to draw.
    void pollEvents() {
        while (!app_->destroyRequested) {
            android_poll_source* src = nullptr;
            const int id = ALooper_pollOnce(animating() ? 0 : -1, nullptr, nullptr, reinterpret_cast<void**>(&src));
            if (id == ALOOPER_POLL_TIMEOUT || id == ALOOPER_POLL_ERROR) return;
            if (id == kLooperSensor) readAttitude();
            else if (id >= 0 && src) src->process(app_, src);
        }
    }

    void readAttitude() {
        AttitudeSample a;
        const auto rot = static_cast<input::DisplayRotation>(gDisplay.rotation & 3);
        while (attitude_.next(&a))
            if (playing_) game_.onAttitude(a.t, a.q, rot, a.hasHeading);
    }

    void command(int32_t c) {
        switch (c) {
            case APP_CMD_INIT_WINDOW:
                if (app_->window) attachWindow();
                break;
            case APP_CMD_TERM_WINDOW:
                egl_.detach();
                break;
            case APP_CMD_RESUME:
                resumed_ = true;
                clock_.reset();
                attitude_.enable(true);
                if (playing_) {
                    game_.onResume();
                    audio_.start(&game_);
                }
                break;
            case APP_CMD_PAUSE:
                resumed_ = false;
                attitude_.enable(false);
                if (playing_) {
                    game_.onPause();
                    audio_.stop();
                    java_.vibrate(0, 0);
                    haptics_.reset();
                }
                break;
            default: break;
        }
    }

    int32_t input(AInputEvent* e) {
        if (AInputEvent_getType(e) == AINPUT_EVENT_TYPE_KEY) {
            if (AKeyEvent_getKeyCode(e) != AKEYCODE_BACK) return 0;
            // Back pauses the flight; back again leaves the app.
            if (!playing_ || game_.paused()) return 0;
            if (AKeyEvent_getAction(e) == AKEY_EVENT_ACTION_UP) game_.onBack();
            return 1;
        }
        if (AInputEvent_getType(e) != AINPUT_EVENT_TYPE_MOTION || !playing_) return 0;
        const int32_t a = AMotionEvent_getAction(e);
        MotionPointer p[input::kMaxPointers];
        const int n = std::min(static_cast<int>(AMotionEvent_getPointerCount(e)), input::kMaxPointers);
        for (int i = 0; i < n; ++i)
            p[i] = {AMotionEvent_getPointerId(e, static_cast<size_t>(i)), AMotionEvent_getX(e, static_cast<size_t>(i)),
                    AMotionEvent_getY(e, static_cast<size_t>(i))};
        input::TouchEvent ev[input::kMaxPointers];
        const int m = decodeMotion(a & AMOTION_EVENT_ACTION_MASK,
                                   (a & AMOTION_EVENT_ACTION_POINTER_INDEX_MASK) >> AMOTION_EVENT_ACTION_POINTER_INDEX_SHIFT,
                                   p, n, ev, input::kMaxPointers);
        for (int i = 0; i < m; ++i) game_.onTouch(ev[i]);
        return 1;
    }

    void attachWindow() {
        bool fresh = false;
        if (!egl_.attach(app_->window, &fresh)) return;
        if (fresh) glReady_ = false;
        egl_.querySize(&w_, &h_);
        fps_ = 0;  // a new surface needs its frame rate set again
        clock_.reset();
    }

    void contextLost() {
        if (glReady_) game_.onContextLost();
        glReady_ = false;
        egl_.destroy();
        if (app_->window) attachWindow();
    }

    void present() {
        switch (egl_.swap()) {
            case SwapResult::Ok: break;
            case SwapResult::ContextLost: contextLost(); break;
            case SwapResult::SurfaceLost:
                egl_.detach();
                if (app_->window) attachWindow();
                break;
        }
    }

    // Plain clears: visible before any shader exists.
    void drawLoading() {
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glClearColor(0.07f, 0.10f, 0.14f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        const int bw = w_ / 3, bh = std::max(2, h_ / 180), x0 = (w_ - bw) / 2, y0 = h_ / 2;
        glEnable(GL_SCISSOR_TEST);
        glScissor(x0, y0, bw, bh);
        glClearColor(0.16f, 0.21f, 0.27f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        const double s = std::fmod(monotonic() * 0.6, 1.0);  // a moving segment: duration is unknown
        const int seg = bw / 4;
        glScissor(x0 + static_cast<int>(s * (bw - seg)), y0, seg, bh);
        glClearColor(0.95f, 0.62f, 0.20f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        glDisable(GL_SCISSOR_TEST);
        present();
    }

    bool startGl() {
        std::string err;
        if (!game_.init(cfg_, w_, h_, gDisplay.dpi, &err)) {
            LOGE("graphics start failed: %s", err.c_str());
            loadState_ = -1;
            return false;
        }
        glReady_ = true;
        gDisplay.changed = true;
        game_.setDynamicResolution(true);
        const Game::Startup st = game_.startup();
        LOGI("start: world %.0f ms (%s), GL %.0f ms; %dx%d, %.0f dpi", st.worldMs,
             st.worldFromCache ? "cache" : "generated", st.glMs, w_, h_, static_cast<double>(gDisplay.dpi));
        if (!playing_) {
            playing_ = true;
            audio_.start(&game_);
        }
        clock_.reset();
        return true;
    }

    void updateDisplay() {
        int w = 0, h = 0;
        egl_.querySize(&w, &h);
        if (w > 0 && h > 0 && (w != w_ || h != h_)) {
            w_ = w;
            h_ = h;
            game_.resize(w, h);
            gDisplay.changed = true;
        }
        const int fps = cap_.update(thermalStatus_);
        if (fps != fps_) {
            fps_ = fps;
            egl_.setFrameRate(fps, static_cast<double>(gDisplay.refreshHz));
            game_.setFrameInterval(1.0 / fps);
        }
        if (!gDisplay.changed.exchange(false)) return;
        game_.setSafeInsets(gDisplay.insets[0], gDisplay.insets[1], gDisplay.insets[2], gDisplay.insets[3]);
        IRect r[kMaxExclusionRects];
        java_.setExclusion(r, gestureExclusionRects(game_.touchLayout(), static_cast<double>(gDisplay.dpi), r));
    }

    void drawFrame() {
        const int state = loadState_;
        if (state < 0) {  // nothing to show: leave instead of a frozen screen
            ANativeActivity_finish(app_->activity);
            resumed_ = false;
            return;
        }
        if (state == 0) {
            drawLoading();
            return;
        }
        if (loader_.joinable()) loader_.join();
        if (!glReady_) readDebugOptions();  // some switches act at start only
        if (!glReady_ && !startGl()) return;

        const double now = monotonic();
        if (now >= nextSlow_) {  // binder call
            nextSlow_ = now + 2.0;
            readDebugOptions();
            thermalStatus_ = thermal_.status();
            const Game::Stats s = game_.stats();
            LOGI("fps %.1f gpu %.1f ms cpu %.1f ms sim %.2f ms scale %.2f draws %d tris %lld thermal %d", s.fps, s.gpuMs,
                 s.renderCpuMs, s.simMsPerFrame, static_cast<double>(s.renderScale), s.draws, s.tris, thermalStatus_);
        }
        updateDisplay();
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        game_.frame(clock_.tick(now, static_cast<double>(gDisplay.refreshHz)));
        const input::HapticOutput h = game_.takeHaptic();
        if (haptics_.allow({h.send, h.android, h.durationMs}, now)) java_.vibrate(h.android, h.durationMs);
        audio_.poll();
        present();
    }

    // adb shell setprop debug.trike.opt "0.75,terrain,clouds": fixed render scale (0 = automatic) and parts to skip.
    void readDebugOptions() {
        char v[PROP_VALUE_MAX] = {};
        __system_property_get("debug.trike.opt", v);
        if (debugText_ == v) return;
        debugText_ = v;
        render::DebugOptions& o = render::debugOptions();
        o.scale = static_cast<float>(atof(v));
        const char* list = strchr(v, ',');
        o.skip = list ? std::string(list) + "," : std::string();
        LOGI("debug options: scale %.2f skip '%s'", static_cast<double>(o.scale), o.skip.c_str());
    }

    void stop() {
        audio_.stop();
        if (loader_.joinable()) loader_.join();
        attitude_.enable(false);
        attitude_.close();
        if (glReady_) {
            if (egl_.ready()) game_.shutdown();
            else game_.onContextLost();  // no surface: the context cannot be made current any more
        }
        glReady_ = false;
        egl_.destroy();
        java_.detach();
    }

    android_app* app_;
    GameConfig cfg_{};
    Game game_;
    EglWindow egl_;
    AudioOut audio_;
    AttitudeSensor attitude_;
    JavaBridge java_;
    Thermal thermal_;
    FrameRateCap cap_;
    HapticLimiter haptics_{0.03};
    FrameClock clock_;
    std::thread loader_;
    std::atomic<int> loadState_{0};  // 0 loading, 1 ready, -1 failed
    int w_{0}, h_{0}, fps_{0}, thermalStatus_{kThermalNone};
    double nextSlow_{0.0};
    std::string debugText_;
    bool resumed_{false}, glReady_{false}, playing_{false};
};

}  // namespace

extern "C" JNIEXPORT void JNICALL Java_com_trikesim_app_TrikeActivity_nativeSetDisplay(JNIEnv*, jclass, jint rotation,
                                                                                       jfloat hz, jfloat dpi, jint l,
                                                                                       jint t, jint r, jint b) {
    gDisplay.rotation = rotation;
    if (hz >= 24.0f) gDisplay.refreshHz = hz;
    if (dpi > 0.0f) gDisplay.dpi = dpi;
    const int v[4] = {l, t, r, b};
    for (int i = 0; i < 4; ++i) gDisplay.insets[i] = v[i];
    gDisplay.changed = true;
}

void android_main(android_app* app) {
    auto a = std::make_unique<App>(app);
    a->run();
}
