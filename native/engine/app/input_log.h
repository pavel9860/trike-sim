// Binary input log: the configuration, then control changes and resets by step number. Little-endian.
//   "TRKLOG1\n" | seed u64 | wind speed, wind from, turbulence, time of day f64 | engine i32 | flags u8 (1 = air start)
//   records: tag u8 | step delta varint | changed axes i16 (tag bits 0..5) | flags u8 (tag bit 6)
//   tag 0x80 = reset, tag 0xff = end of the log
#pragma once
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "app/session.h"

namespace trike::app {

class InputRecorder {
public:
    ~InputRecorder() { close(); }
    bool open(const std::string& path, const GameConfig& cfg);
    bool active() const { return f_ != nullptr; }
    void input(const PackedInput& p);  // call once per step, before it
    void reset();                      // a reset before the coming step
    void close();

private:
    void record(uint8_t tag);
    FILE* f_{nullptr};
    PackedInput last_{};
    uint64_t step_{0}, lastStep_{0};
};

class InputPlayer {
public:
    static bool readConfig(const std::string& path, GameConfig* cfg, std::string* err);
    bool open(const std::string& path, std::string* err);
    bool active() const { return active_; }
    // Input of the coming step; *reset tells to reset the flight first. False once the log has ended.
    bool next(PackedInput* p, bool* reset);
    bool finished() const { return active_ && step_ >= endStep_; }
    void close() { active_ = false; data_.clear(); }

private:
    struct Record {
        uint64_t step;
        uint8_t tag;
        size_t payload;
    };
    bool parse(size_t* pos, uint64_t base, Record* r) const;
    std::vector<uint8_t> data_;
    PackedInput cur_{};
    Record rec_{};
    uint64_t step_{0}, endStep_{0};
    size_t pos_{0};
    bool active_{false}, have_{false};
};

}  // namespace trike::app
