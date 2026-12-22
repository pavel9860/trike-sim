// Minimal PNG writer (8-bit grey/RGB/RGBA, uncompressed deflate blocks) for screenshots and test images.
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace trike::render {

uint32_t crc32(const uint8_t* data, size_t n);    // ISO 3309, as used by PNG
uint32_t adler32(const uint8_t* data, size_t n);  // RFC 1950
// channels: 1, 3 or 4. flipY: the first row in `px` is the bottom one (glReadPixels order).
std::vector<uint8_t> encodePng(const uint8_t* px, int w, int h, int channels, bool flipY);
bool writePng(const std::string& path, const uint8_t* px, int w, int h, int channels, bool flipY);

}  // namespace trike::render
