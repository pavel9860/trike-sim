#include "app/input_log.h"

#include <cmath>
#include <cstring>

namespace trike::app {

namespace {

constexpr char kMagic[] = "TRKLOG1\n";
constexpr size_t kMagicSize = 8, kHeaderSize = kMagicSize + 8 + 4 * 8 + 4 + 1;
constexpr uint8_t kTagFlags = 0x40, kTagReset = 0x80, kTagEnd = 0xff;

template <class T>
void put(std::vector<uint8_t>& b, T v) {
    uint8_t raw[sizeof(T)];
    std::memcpy(raw, &v, sizeof(T));
    b.insert(b.end(), raw, raw + sizeof(T));
}

template <class T>
T get(const uint8_t* p) {
    T v;
    std::memcpy(&v, p, sizeof(T));
    return v;
}

bool fail(std::string* err, const char* msg) {
    if (err) *err = msg;
    return false;
}

bool readFile(const std::string& path, std::vector<uint8_t>* out) {
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return false;
    uint8_t buf[4096];
    out->clear();
    for (size_t n; (n = std::fread(buf, 1, sizeof buf, f)) > 0;) out->insert(out->end(), buf, buf + n);
    const bool ok = std::ferror(f) == 0;
    std::fclose(f);
    return ok;
}

bool parseHeader(const std::vector<uint8_t>& d, GameConfig* cfg, std::string* err) {
    if (d.size() < kHeaderSize || std::memcmp(d.data(), kMagic, kMagicSize) != 0) return fail(err, "not a flight log");
    const uint8_t* p = d.data() + kMagicSize;
    GameConfig c;
    c.seed = get<uint64_t>(p);
    c.windSpeed10m = get<double>(p + 8);
    c.windFromDeg = get<double>(p + 16);
    c.turbulence = get<double>(p + 24);
    c.timeOfDayH = get<double>(p + 32);
    c.engineType = get<int32_t>(p + 40);
    c.startInAir = (p[44] & 1) != 0;
    if (!std::isfinite(c.windSpeed10m) || !std::isfinite(c.windFromDeg) || !std::isfinite(c.turbulence) ||
        !std::isfinite(c.timeOfDayH) || (c.engineType != 912 && c.engineType != 582))
        return fail(err, "flight log header is damaged");
    if (cfg) *cfg = c;
    return true;
}

}  // namespace

bool InputRecorder::open(const std::string& path, const GameConfig& c) {
    close();
    f_ = std::fopen(path.c_str(), "wb");
    if (!f_) return false;
    std::vector<uint8_t> b(kMagic, kMagic + kMagicSize);
    put(b, c.seed);
    put(b, c.windSpeed10m);
    put(b, c.windFromDeg);
    put(b, c.turbulence);
    put(b, c.timeOfDayH);
    put(b, static_cast<int32_t>(c.engineType));
    put(b, static_cast<uint8_t>(c.startInAir ? 1 : 0));
    std::fwrite(b.data(), 1, b.size(), f_);
    last_ = {};
    step_ = lastStep_ = 0;
    return true;
}

void InputRecorder::record(uint8_t tag) {
    std::fputc(tag, f_);
    uint64_t d = step_ - lastStep_;
    lastStep_ = step_;
    for (; d >= 0x80; d >>= 7) std::fputc(static_cast<int>(d & 0x7f) | 0x80, f_);
    std::fputc(static_cast<int>(d), f_);
}

void InputRecorder::input(const PackedInput& p) {
    if (!f_) return;
    uint8_t tag = p.flags != last_.flags ? kTagFlags : 0;
    for (int i = 0; i < PackedInput::kAxes; ++i)
        if (p.axis[i] != last_.axis[i]) tag = static_cast<uint8_t>(tag | 1 << i);
    if (tag) {
        record(tag);
        for (int i = 0; i < PackedInput::kAxes; ++i)
            if (tag & 1 << i) std::fwrite(&p.axis[i], sizeof(int16_t), 1, f_);
        if (tag & kTagFlags) std::fputc(p.flags, f_);
        last_ = p;
    }
    ++step_;
}

void InputRecorder::reset() {
    if (f_) record(kTagReset);
}

void InputRecorder::close() {
    if (!f_) return;
    record(kTagEnd);
    std::fclose(f_);
    f_ = nullptr;
}

bool InputPlayer::readConfig(const std::string& path, GameConfig* cfg, std::string* err) {
    std::vector<uint8_t> d;
    if (!readFile(path, &d)) return fail(err, "flight log cannot be read");
    return parseHeader(d, cfg, err);
}

bool InputPlayer::parse(size_t* pos, uint64_t base, Record* r) const {
    size_t p = *pos;
    if (p >= data_.size()) return false;
    r->tag = data_[p++];
    uint64_t d = 0;
    for (int shift = 0;; shift += 7) {
        if (p >= data_.size() || shift > 56) return false;
        const uint8_t b = data_[p++];
        d |= static_cast<uint64_t>(b & 0x7f) << shift;
        if (!(b & 0x80)) break;
    }
    r->step = base + d;
    r->payload = p;
    if (!(r->tag & kTagReset)) {
        for (int i = 0; i < PackedInput::kAxes; ++i) p += r->tag & 1 << i ? sizeof(int16_t) : 0;
        p += r->tag & kTagFlags ? 1 : 0;
    }
    if (p > data_.size()) return false;
    *pos = p;
    return true;
}

bool InputPlayer::open(const std::string& path, std::string* err) {
    close();
    if (!readFile(path, &data_)) return fail(err, "flight log cannot be read");
    if (!parseHeader(data_, nullptr, err)) return false;
    // Validates every record up front, so next() needs no error path.
    size_t p = kHeaderSize;
    uint64_t base = 0;
    Record r{};
    do {
        if (!parse(&p, base, &r)) return fail(err, "flight log is incomplete");
        base = r.step;
    } while (r.tag != kTagEnd);
    endStep_ = r.step;
    step_ = 0;
    cur_ = {};
    pos_ = kHeaderSize;
    active_ = true;
    have_ = parse(&pos_, 0, &rec_);
    return true;
}

bool InputPlayer::next(PackedInput* out, bool* reset) {
    *reset = false;
    if (!active_ || step_ >= endStep_) return false;
    while (have_ && rec_.step == step_ && rec_.tag != kTagEnd) {
        if (rec_.tag == kTagReset) {
            *reset = true;
        } else {
            size_t p = rec_.payload;
            for (int i = 0; i < PackedInput::kAxes; ++i)
                if (rec_.tag & 1 << i) {
                    cur_.axis[i] = get<int16_t>(&data_[p]);
                    p += sizeof(int16_t);
                }
            if (rec_.tag & kTagFlags) cur_.flags = data_[p];
        }
        have_ = parse(&pos_, rec_.step, &rec_);
    }
    ++step_;
    *out = cur_;
    return true;
}

}  // namespace trike::app
