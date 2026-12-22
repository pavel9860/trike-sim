// Serialization of the generated world: one field list used for the cache file, its checksum and memory accounting.
#include <cstdio>
#include <cstring>
#include <type_traits>

#include "world/builder.h"

namespace trike {
namespace {

constexpr uint32_t kMagic = 0x574b5254;  // "TRKW"
constexpr uint32_t kVersion = 2;
constexpr uint64_t kMaxPayload = 256u << 20;

// Four-lane multiply-xorshift hash over 8-byte words.
uint64_t hashBytes(const uint8_t* p, size_t n) {
    uint64_t lane[4] = {0x9e3779b97f4a7c15ULL, 0xbf58476d1ce4e5b9ULL, 0x94d049bb133111ebULL, 0x2545f4914f6cdd1dULL};
    auto mix = [](uint64_t h, uint64_t v) {
        h = (h ^ v) * 0x100000001b3ULL;
        return h ^ (h >> 29);
    };
    size_t i = 0;
    for (; i + 32 <= n; i += 32)
        for (int k = 0; k < 4; ++k) {
            uint64_t v;
            std::memcpy(&v, p + i + 8 * k, 8);
            lane[k] = mix(lane[k], v);
        }
    for (; i < n; ++i) lane[0] = mix(lane[0], p[i]);
    uint64_t h = mix(lane[0], n);
    for (int k = 1; k < 4; ++k) h = mix(h, lane[k]);
    return h;
}

struct Writer {
    std::vector<uint8_t> out;
    template <class T>
    void pod(const T& v) {
        static_assert(std::is_trivially_copyable_v<T>);
        const uint8_t* p = reinterpret_cast<const uint8_t*>(&v);
        out.insert(out.end(), p, p + sizeof(T));
    }
    template <class T>
    void vec(const std::vector<T>& v) {
        static_assert(std::is_trivially_copyable_v<T>);
        pod(static_cast<uint64_t>(v.size()));
        const uint8_t* p = reinterpret_cast<const uint8_t*>(v.data());
        out.insert(out.end(), p, p + v.size() * sizeof(T));
    }
};

struct Reader {
    const uint8_t* p;
    size_t left;
    bool ok{true};
    template <class T>
    void pod(T& v) {
        if (!ok || left < sizeof(T)) { ok = false; return; }
        std::memcpy(&v, p, sizeof(T));
        p += sizeof(T);
        left -= sizeof(T);
    }
    template <class T>
    void vec(std::vector<T>& v) {
        uint64_t n = 0;
        pod(n);
        if (!ok || n > left / sizeof(T)) { ok = false; return; }
        v.resize(static_cast<size_t>(n));
        if (n) std::memcpy(v.data(), p, static_cast<size_t>(n) * sizeof(T));
        p += n * sizeof(T);
        left -= static_cast<size_t>(n) * sizeof(T);
    }
};

}  // namespace

struct WorldIo {
    template <class A>
    static void visit(World& w, A& a) {
        Heightfield& t = w.terrain_;
        a.pod(t.g_.size); a.pod(t.g_.dx); a.pod(t.g_.n0); a.pod(t.g_.e0);
        Airfield& f = t.af_;
        uint8_t paved = f.paved;
        a.pod(f.n); a.pod(f.e); a.pod(f.elevation); a.pod(f.heading); a.pod(f.takeoffHeading); a.pod(f.length);
        a.pod(f.width); a.pod(f.axisN); a.pod(f.axisE); a.pod(paved);
        f.paved = paved != 0;
        a.vec(t.h_); a.vec(t.water_); a.vec(t.lc_); a.vec(t.tint_);
        uint64_t rivers = w.rivers_.size();
        a.pod(rivers);
        if (rivers > 100000) return;
        w.rivers_.resize(static_cast<size_t>(rivers));
        for (River& r : w.rivers_) {
            a.pod(r.joinsRiver);
            a.vec(r.v);
        }
        a.vec(w.villages_); a.vec(w.buildings_); a.vec(w.trees_); a.vec(w.areaKm2_); a.vec(w.receivers_);
        a.pod(w.hMin_); a.pod(w.hScale_);
        uint64_t roads = w.roads_.size();
        a.pod(roads);
        if (roads > 100000) return;
        w.roads_.resize(static_cast<size_t>(roads));
        for (Road& r : w.roads_) {
            a.pod(r.width);
            a.pod(r.kind);
            a.vec(r.v);
        }
        a.vec(w.bridges_); a.vec(w.lakes_); a.vec(w.props_);
    }
    static std::vector<uint8_t> serialize(World& w) {
        Writer out;
        out.out.reserve(w.memoryBytes() + 4096);
        visit(w, out);
        return std::move(out.out);
    }
};

uint64_t WorldIoChecksum(World& w) {
    const std::vector<uint8_t> bytes = WorldIo::serialize(w);
    return hashBytes(bytes.data(), bytes.size());
}

size_t World::memoryBytes() const {
    size_t b = sizeof(World) + (terrain_.h_.size() + terrain_.water_.size()) * sizeof(float) + terrain_.lc_.size() +
               terrain_.tint_.size() + villages_.size() * sizeof(Village) + buildings_.size() * sizeof(Building) +
               trees_.size() * sizeof(TreeInstance) + areaKm2_.size() * sizeof(float) + receivers_.size() * sizeof(int32_t) +
               rivers_.size() * sizeof(River);
    for (const River& r : rivers_) b += r.v.size() * sizeof(RiverVertex);
    b += roads_.size() * sizeof(Road) + bridges_.size() * sizeof(Bridge) + lakes_.size() * sizeof(Lake) +
         props_.size() * sizeof(Prop);
    for (const Road& r : roads_) b += r.v.size() * sizeof(RoadVertex);
    return b;
}

namespace {
struct Header {
    uint32_t magic, version;
    uint64_t seed;
    double windFromRad, riverAreaKm2;
    uint64_t paved, payload, checksum;
};
static_assert(sizeof(Header) == 56);
}  // namespace

bool World::save(const char* path) const {
    // The serializer only reads through this reference.
    const std::vector<uint8_t> bytes = WorldIo::serialize(const_cast<World&>(*this));
    const Header h{kMagic, kVersion, cfg_.seed, cfg_.windFromRad, cfg_.riverAreaKm2, cfg_.pavedRunway ? 1u : 0u,
                   bytes.size(), hashBytes(bytes.data(), bytes.size())};
    FILE* f = std::fopen(path, "wb");
    if (!f) return false;
    bool ok = std::fwrite(&h, sizeof h, 1, f) == 1 && std::fwrite(bytes.data(), 1, bytes.size(), f) == bytes.size();
    ok = std::fclose(f) == 0 && ok;
    if (!ok) std::remove(path);
    return ok;
}

bool World::load(const char* path, const WorldConfig& cfg, World* out) {
    FILE* f = std::fopen(path, "rb");
    if (!f) return false;
    Header h{};
    std::vector<uint8_t> bytes;
    bool ok = std::fread(&h, sizeof h, 1, f) == 1 && h.magic == kMagic && h.version == kVersion && h.seed == cfg.seed &&
              h.windFromRad == cfg.windFromRad && h.riverAreaKm2 == cfg.riverAreaKm2 &&
              h.paved == (cfg.pavedRunway ? 1u : 0u) && h.payload <= kMaxPayload;
    if (ok) {
        bytes.resize(static_cast<size_t>(h.payload));
        ok = std::fread(bytes.data(), 1, bytes.size(), f) == bytes.size() && hashBytes(bytes.data(), bytes.size()) == h.checksum;
    }
    std::fclose(f);
    if (!ok) return false;
    World w;
    w.cfg_ = cfg;
    Reader in{bytes.data(), bytes.size()};
    WorldIo::visit(w, in);
    const size_t samples = static_cast<size_t>(w.terrain_.g_.size) * static_cast<size_t>(w.terrain_.g_.size);
    if (!in.ok || in.left != 0 || w.terrain_.g_.size != kWorldSize || w.terrain_.h_.size() != samples ||
        w.terrain_.water_.size() != samples || w.terrain_.lc_.size() != samples || w.terrain_.tint_.size() != samples ||
        w.areaKm2_.size() != samples || w.receivers_.size() != samples)
        return false;
    w.macro_ = std::make_shared<const MacroShape>(cfg.seed);
    w.checksum_ = h.checksum;
    *out = std::move(w);
    return true;
}

}  // namespace trike
