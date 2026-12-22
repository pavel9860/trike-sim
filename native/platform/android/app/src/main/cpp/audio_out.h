// Low-latency AAudio output that pulls samples from the game.
#pragma once
#include <aaudio/AAudio.h>

#include <atomic>

namespace trike {
class Game;
}

namespace trike::plat {

class AudioOut {
public:
    ~AudioOut() { stop(); }
    bool start(Game* game);
    void stop();
    // Re-opens the stream after a device change (headphones plugged in, Bluetooth). Call once per frame.
    void poll();

private:
    static aaudio_data_callback_result_t onData(AAudioStream* s, void* user, void* data, int32_t frames);
    static void onError(AAudioStream* s, void* user, aaudio_result_t error);
    AAudioStream* stream_{nullptr};
    Game* game_{nullptr};
    int32_t xruns_{0};
    std::atomic<bool> lost_{false};
};

}  // namespace trike::plat
