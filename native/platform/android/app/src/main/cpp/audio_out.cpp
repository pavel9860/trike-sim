#include "audio_out.h"

#include "app/game.h"
#include "log.h"

namespace trike::plat {

aaudio_data_callback_result_t AudioOut::onData(AAudioStream* s, void* user, void* data, int32_t frames) {
    auto* self = static_cast<AudioOut*>(user);
    self->game_->renderAudio(static_cast<float*>(data), frames, AAudioStream_getChannelCount(s),
                             AAudioStream_getSampleRate(s));
    return AAUDIO_CALLBACK_RESULT_CONTINUE;
}

void AudioOut::onError(AAudioStream*, void* user, aaudio_result_t error) {
    LOGW("audio stream lost: %s", AAudio_convertResultToText(error));
    static_cast<AudioOut*>(user)->lost_ = true;  // a stream must not be closed from its own callback
}

bool AudioOut::start(Game* game) {
    stop();
    game_ = game;
    AAudioStreamBuilder* b = nullptr;
    if (AAudio_createStreamBuilder(&b) != AAUDIO_OK) return false;
    AAudioStreamBuilder_setFormat(b, AAUDIO_FORMAT_PCM_FLOAT);
    AAudioStreamBuilder_setChannelCount(b, 2);
    AAudioStreamBuilder_setPerformanceMode(b, AAUDIO_PERFORMANCE_MODE_LOW_LATENCY);
    AAudioStreamBuilder_setSharingMode(b, AAUDIO_SHARING_MODE_SHARED);
    AAudioStreamBuilder_setUsage(b, AAUDIO_USAGE_GAME);
    AAudioStreamBuilder_setContentType(b, AAUDIO_CONTENT_TYPE_SONIFICATION);
    AAudioStreamBuilder_setDataCallback(b, onData, this);
    AAudioStreamBuilder_setErrorCallback(b, onError, this);
    aaudio_result_t r = AAudioStreamBuilder_openStream(b, &stream_);
    AAudioStreamBuilder_delete(b);
    if (r != AAUDIO_OK) {
        LOGE("audio open failed: %s", AAudio_convertResultToText(r));
        stream_ = nullptr;
        return false;
    }
    const int32_t burst = AAudioStream_getFramesPerBurst(stream_);
    AAudioStream_setBufferSizeInFrames(stream_, 2 * burst);
    xruns_ = 0;
    r = AAudioStream_requestStart(stream_);
    LOGI("audio: %d Hz, %d channels, burst %d, start %s", AAudioStream_getSampleRate(stream_),
         AAudioStream_getChannelCount(stream_), burst, AAudio_convertResultToText(r));
    if (r != AAUDIO_OK) stop();
    return stream_ != nullptr;
}

void AudioOut::stop() {
    if (stream_) {
        AAudioStream_requestStop(stream_);
        AAudioStream_close(stream_);  // waits for a running callback
        stream_ = nullptr;
    }
    lost_ = false;
}

void AudioOut::poll() {
    if (lost_.exchange(false)) {
        start(game_);
        return;
    }
    if (!stream_) return;
    const int32_t x = AAudioStream_getXRunCount(stream_);
    if (x > xruns_) {  // underrun: one burst more latency
        xruns_ = x;
        AAudioStream_setBufferSizeInFrames(
            stream_, AAudioStream_getBufferSizeInFrames(stream_) + AAudioStream_getFramesPerBurst(stream_));
    }
}

}  // namespace trike::plat
