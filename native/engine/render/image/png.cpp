#include "render/image/png.h"

#include <algorithm>
#include <cstdio>

namespace trike::render {

uint32_t crc32(const uint8_t* data, size_t n) {
    static const struct Table {
        uint32_t t[256];
        Table() : t() {
            for (uint32_t i = 0; i < 256; ++i) {
                uint32_t c = i;
                for (int k = 0; k < 8; ++k) c = (c & 1u) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
                t[i] = c;
            }
        }
    } table;
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; ++i) c = table.t[(c ^ data[i]) & 0xFFu] ^ (c >> 8);
    return c ^ 0xFFFFFFFFu;
}

uint32_t adler32(const uint8_t* data, size_t n) {
    uint32_t a = 1, b = 0;
    while (n > 0) {
        const size_t k = std::min<size_t>(n, 5552);  // largest run without 32-bit overflow
        for (size_t i = 0; i < k; ++i) {
            a += data[i];
            b += a;
        }
        a %= 65521u;
        b %= 65521u;
        data += k;
        n -= k;
    }
    return (b << 16) | a;
}

namespace {
void put32(std::vector<uint8_t>& v, uint32_t x) {
    for (int s = 24; s >= 0; s -= 8) v.push_back(static_cast<uint8_t>(x >> s));
}
void chunk(std::vector<uint8_t>& png, const char* type, const std::vector<uint8_t>& data) {
    put32(png, static_cast<uint32_t>(data.size()));
    const size_t start = png.size();
    png.insert(png.end(), type, type + 4);
    png.insert(png.end(), data.begin(), data.end());
    put32(png, crc32(png.data() + start, png.size() - start));
}
}  // namespace

std::vector<uint8_t> encodePng(const uint8_t* px, int w, int h, int channels, bool flipY) {
    std::vector<uint8_t> png = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
    if (w <= 0 || h <= 0 || (channels != 1 && channels != 3 && channels != 4)) return {};
    std::vector<uint8_t> ihdr;
    put32(ihdr, static_cast<uint32_t>(w));
    put32(ihdr, static_cast<uint32_t>(h));
    const uint8_t type = channels == 1 ? 0 : (channels == 3 ? 2 : 6);
    for (uint8_t b : {uint8_t{8}, type, uint8_t{0}, uint8_t{0}, uint8_t{0}}) ihdr.push_back(b);
    chunk(png, "IHDR", ihdr);

    const size_t row = static_cast<size_t>(w) * static_cast<size_t>(channels);
    std::vector<uint8_t> raw;
    raw.reserve((row + 1) * static_cast<size_t>(h));
    for (int y = 0; y < h; ++y) {
        const uint8_t* src = px + row * static_cast<size_t>(flipY ? h - 1 - y : y);
        raw.push_back(0);  // filter: none
        raw.insert(raw.end(), src, src + row);
    }
    std::vector<uint8_t> z = {0x78, 0x01};
    z.reserve(raw.size() + raw.size() / 65535 * 5 + 16);
    for (size_t pos = 0; pos < raw.size();) {
        const size_t n = std::min<size_t>(raw.size() - pos, 65535);
        z.push_back(pos + n == raw.size() ? 1 : 0);
        z.push_back(static_cast<uint8_t>(n & 0xFF));
        z.push_back(static_cast<uint8_t>(n >> 8));
        z.push_back(static_cast<uint8_t>(~n & 0xFF));
        z.push_back(static_cast<uint8_t>((~n >> 8) & 0xFF));
        z.insert(z.end(), raw.begin() + static_cast<std::ptrdiff_t>(pos),
                 raw.begin() + static_cast<std::ptrdiff_t>(pos + n));
        pos += n;
    }
    put32(z, adler32(raw.data(), raw.size()));
    chunk(png, "IDAT", z);
    chunk(png, "IEND", {});
    return png;
}

bool writePng(const std::string& path, const uint8_t* px, int w, int h, int channels, bool flipY) {
    const std::vector<uint8_t> png = encodePng(px, w, h, channels, flipY);
    if (png.empty()) return false;
    std::FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    const bool ok = std::fwrite(png.data(), 1, png.size(), f) == png.size();
    return std::fclose(f) == 0 && ok;
}

}  // namespace trike::render
