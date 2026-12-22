// Device attitude from the best sensor the phone has.
#pragma once
#include <android/sensor.h>

#include "core/math.h"

struct ALooper;

namespace trike::plat {

struct AttitudeSample {
    double t{0.0};  // sensor clock [s]
    Quat q{};       // device to world (x east-ish, y north-ish, z up)
    bool hasHeading{true};
};

class AttitudeSensor {
public:
    void open(ALooper* looper, int ident);
    void close();
    void enable(bool on);
    bool next(AttitudeSample* out);  // false when the queue is empty

private:
    ASensorManager* mgr_{nullptr};
    const ASensor* sensor_{nullptr};
    ASensorEventQueue* queue_{nullptr};
    int type_{0};
    Vec3 g_{};  // low-passed gravity direction (accelerometer fallback)
    double lastT_{0.0};
};

}  // namespace trike::plat
