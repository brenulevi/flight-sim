#pragma once

#include <filesystem>
#include <span>
#include <vector>

struct ImageData
{
    int width;
    int height;
    std::vector<unsigned char> pixels;
};

// Decode tightly packed RGBA8 while preserving the input row order.
ImageData decodeImage(std::span<const unsigned char> encodedImage);
ImageData loadImage(const std::filesystem::path& path);
