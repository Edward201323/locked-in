#include "png.h"

#include <algorithm>
#include <cstdint>
#include <fstream>

namespace {

void appendBigEndian(std::string& out, uint32_t value) {
    for (int shift = 24; shift >= 0; shift -= 8) out.push_back(static_cast<char>(value >> shift));
}

uint32_t crc32(const std::string& bytes) {
    uint32_t crc = 0xFFFFFFFFu;
    for (unsigned char byte : bytes) {
        crc ^= byte;
        for (int bit = 0; bit < 8; ++bit) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1)));
    }
    return ~crc;
}

void appendChunk(std::string& out, const char* type, const std::string& data) {
    appendBigEndian(out, static_cast<uint32_t>(data.size()));
    std::string body = std::string(type, 4) + data;
    out += body;
    appendBigEndian(out, crc32(body));
}

uint32_t adler32(const std::string& bytes) {
    uint32_t a = 1;
    uint32_t b = 0;
    for (unsigned char byte : bytes) {
        a = (a + byte) % 65521;
        b = (b + a) % 65521;
    }
    return (b << 16) | a;
}

std::string uncompressedZlib(const std::string& data) {
    const size_t kLargestBlock = 65535;
    std::string zlib = "\x78\x01";
    for (size_t start = 0; start < data.size(); start += kLargestBlock) {
        const size_t size = std::min(kLargestBlock, data.size() - start);
        const bool isLastBlock = start + size == data.size();
        zlib.push_back(isLastBlock ? 1 : 0);
        zlib.push_back(static_cast<char>(size & 0xFF));
        zlib.push_back(static_cast<char>(size >> 8));
        zlib.push_back(static_cast<char>(~size & 0xFF));
        zlib.push_back(static_cast<char>((~size >> 8) & 0xFF));
        zlib.append(data, start, size);
    }
    appendBigEndian(zlib, adler32(data));
    return zlib;
}

}

bool writePng(const std::string& path, int width, int height, const std::vector<unsigned char>& rgb) {
    std::string rows;
    rows.reserve(static_cast<size_t>(height) * (width * 3 + 1));
    const char kNoFilter = 0;
    for (int y = 0; y < height; ++y) {
        rows.push_back(kNoFilter);
        rows.append(reinterpret_cast<const char*>(&rgb[static_cast<size_t>(y) * width * 3]), width * 3);
    }

    std::string header;
    appendBigEndian(header, static_cast<uint32_t>(width));
    appendBigEndian(header, static_cast<uint32_t>(height));
    const char kBitsPerChannel = 8, kRgb = 2, kDeflate = 0, kStandardFilters = 0, kNotInterlaced = 0;
    header += {kBitsPerChannel, kRgb, kDeflate, kStandardFilters, kNotInterlaced};

    std::string png = "\x89PNG\r\n\x1a\n";
    appendChunk(png, "IHDR", header);
    appendChunk(png, "IDAT", uncompressedZlib(rows));
    appendChunk(png, "IEND", "");

    std::ofstream file(path, std::ios::binary);
    file.write(png.data(), static_cast<std::streamsize>(png.size()));
    return static_cast<bool>(file);
}
