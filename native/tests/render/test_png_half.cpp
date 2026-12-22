#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>
#include "doctest/doctest.h"
#include "render/image/half.h"
#include "render/image/png.h"

using namespace trike::render;

namespace {
uint32_t be32(const uint8_t* p) { return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | p[3]; }
}  // namespace

TEST_CASE("png: checksums match RFC 1950 / ISO 3309 reference values") {
    const char* s = "123456789";
    CHECK(crc32(reinterpret_cast<const uint8_t*>(s), 9) == 0xCBF43926u);
    const char* w = "Wikipedia";
    CHECK(adler32(reinterpret_cast<const uint8_t*>(w), 9) == 0x11E60398u);
}

TEST_CASE("png: encoder produces a valid stream that round-trips through stored blocks") {
    const int W = 300, H = 230;  // > 65535 raw bytes => several stored blocks
    std::vector<uint8_t> px(size_t(W) * H * 4);
    for (size_t i = 0; i < px.size(); ++i) px[i] = uint8_t((i * 7 + i / 1000) & 0xFF);
    const std::vector<uint8_t> png = encodePng(px.data(), W, H, 4, true);
    const uint8_t sig[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
    REQUIRE(png.size() > 8);
    CHECK(std::memcmp(png.data(), sig, 8) == 0);
    size_t pos = 8;
    std::vector<uint8_t> idat;
    int chunks = 0;
    while (pos + 12 <= png.size()) {
        const uint32_t len = be32(&png[pos]);
        const uint8_t* type = &png[pos + 4];
        CHECK(crc32(type, len + 4) == be32(&png[pos + 8 + len]));
        if (std::memcmp(type, "IHDR", 4) == 0) {
            CHECK(be32(type + 4) == uint32_t(W));
            CHECK(be32(type + 8) == uint32_t(H));
            CHECK(type[12] == 8);
            CHECK(type[13] == 6);
        }
        if (std::memcmp(type, "IDAT", 4) == 0) idat.insert(idat.end(), type + 4, type + 4 + len);
        pos += 12 + len;
        ++chunks;
    }
    CHECK(chunks == 3);
    CHECK(pos == png.size());
    // Inflate stored blocks.
    REQUIRE(idat.size() > 6);
    CHECK(((idat[0] << 8) | idat[1]) % 31 == 0);
    std::vector<uint8_t> raw;
    size_t p = 2;
    bool last = false;
    int blocks = 0;
    while (!last) {
        last = idat[p] & 1;
        CHECK((idat[p] >> 1) == 0);
        const unsigned n = idat[p + 1] | (idat[p + 2] << 8), nn = idat[p + 3] | (idat[p + 4] << 8);
        CHECK((n ^ 0xFFFFu) == nn);
        raw.insert(raw.end(), idat.begin() + long(p + 5), idat.begin() + long(p + 5 + n));
        p += 5 + n;
        ++blocks;
    }
    CHECK(blocks >= 5);
    CHECK(be32(&idat[p]) == adler32(raw.data(), raw.size()));
    REQUIRE(raw.size() == size_t(H) * (W * 4 + 1));
    for (int y = 0; y < H; ++y) {
        CHECK(raw[size_t(y) * (W * 4 + 1)] == 0);
        const uint8_t* src = &px[size_t(H - 1 - y) * W * 4];  // flipY
        CHECK(std::memcmp(&raw[size_t(y) * (W * 4 + 1) + 1], src, size_t(W) * 4) == 0);
    }
}

TEST_CASE("half: IEEE 754 binary16 reference encodings and round trip") {
    CHECK(floatToHalf(1.0f) == 0x3C00);
    CHECK(floatToHalf(-2.0f) == 0xC000);
    CHECK(floatToHalf(65504.0f) == 0x7BFF);
    CHECK(floatToHalf(1e6f) == 0x7C00);
    CHECK(floatToHalf(6.103515625e-05f) == 0x0400);  // smallest normal
    CHECK(floatToHalf(5.9604645e-08f) == 0x0001);     // smallest subnormal
    CHECK(floatToHalf(0.0f) == 0x0000);
    float maxRel = 0.0f;
    for (float x = 1e-4f; x < 6e4f; x *= 1.013f) {
        const float y = halfToFloat(floatToHalf(x));
        maxRel = std::max(maxRel, std::fabs(y - x) / x);
    }
    CHECK(maxRel <= 1.0f / 2048.0f + 1e-7f);
    int mismatches = 0;
    for (uint32_t h = 0; h < 0x7C00; ++h) mismatches += floatToHalf(halfToFloat(uint16_t(h))) != h;
    CHECK(mismatches == 0);
}
