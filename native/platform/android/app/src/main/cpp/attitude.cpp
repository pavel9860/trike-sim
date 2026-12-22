#include "attitude.h"

#include <algorithm>
#include <cmath>

#include "input/tilt.h"
#include "log.h"

namespace trike::plat {

namespace {
constexpr int kPeriodUs = 5000;  // 200 Hz, the fastest rate that needs no permission
}

void AttitudeSensor::open(ALooper* looper, int ident) {
    mgr_ = ASensorManager_getInstanceForPackage("com.trikesim.app");
    if (!mgr_) return;
    // Game rotation vector first: no magnetometer, so no heading jumps near metal.
    for (int t : {ASENSOR_TYPE_GAME_ROTATION_VECTOR, ASENSOR_TYPE_ROTATION_VECTOR, ASENSOR_TYPE_GRAVITY,
                  ASENSOR_TYPE_ACCELEROMETER}) {
        sensor_ = ASensorManager_getDefaultSensor(mgr_, t);
        type_ = t;
        if (sensor_) break;
    }
    if (!sensor_) {
        LOGW("no attitude sensor: tilt steering unavailable");
        return;
    }
    queue_ = ASensorManager_createEventQueue(mgr_, looper, ident, nullptr, nullptr);
    LOGI("attitude sensor: %s (type %d), min delay %d us", ASensor_getName(sensor_), type_, ASensor_getMinDelay(sensor_));
}

void AttitudeSensor::close() {
    if (queue_) ASensorManager_destroyEventQueue(mgr_, queue_);
    queue_ = nullptr;
}

void AttitudeSensor::enable(bool on) {
    if (!queue_) return;
    if (on) {
        const int period = std::max(kPeriodUs, ASensor_getMinDelay(sensor_));
        ASensorEventQueue_registerSensor(queue_, sensor_, period, 0);  // no batching: latency matters
    } else {
        ASensorEventQueue_disableSensor(queue_, sensor_);
    }
}

bool AttitudeSensor::next(AttitudeSample* out) {
    ASensorEvent e;
    if (!queue_ || ASensorEventQueue_getEvents(queue_, &e, 1) < 1) return false;
    out->t = static_cast<double>(e.timestamp) * 1e-9;
    if (type_ == ASENSOR_TYPE_GAME_ROTATION_VECTOR || type_ == ASENSOR_TYPE_ROTATION_VECTOR) {
        out->q = input::quatFromRotationVector(static_cast<double>(e.data[0]), static_cast<double>(e.data[1]),
                                               static_cast<double>(e.data[2]), static_cast<double>(e.data[3]), true);
        out->hasHeading = true;
        return true;
    }
    // Gravity direction in device axes -> shortest rotation that brings it to world up.
    const Vec3 a{static_cast<double>(e.data[0]), static_cast<double>(e.data[1]), static_cast<double>(e.data[2])};
    const double dt = std::clamp(out->t - lastT_, 0.0, 0.1), len = norm(a);
    lastT_ = out->t;
    if (len > 1.0) {
        const double k = type_ == ASENSOR_TYPE_GRAVITY || norm(g_) < 0.5 ? 1.0 : 1.0 - std::exp(-dt / 0.08);
        g_ = g_ + (a * (1.0 / len) - g_) * k;
    }
    const double n = norm(g_);
    if (n < 1e-3) return false;
    const Vec3 u = g_ * (1.0 / n);
    out->q = u.z < -0.999999 ? Quat{0.0, 1.0, 0.0, 0.0} : Quat{1.0 + u.z, u.y, -u.x, 0.0}.normalized();
    out->hasHeading = false;
    return true;
}

}  // namespace trike::plat
