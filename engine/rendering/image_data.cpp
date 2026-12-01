#include "image_data.h"

#include <cstdint>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#define STBI_NO_STDIO
#define STB_IMAGE_IMPLEMENTATION
#include <stb_image.h>

namespace
{
    std::vector<unsigned char> readImageFile(const std::filesystem::path& path)
    {
        std::ifstream file(path, std::ios::binary | std::ios::ate);
        if (!file)
        {
            throw std::runtime_error("Could not open texture file: " + path.string());
        }

        const std::streamoff size = file.tellg();
        if (size <= 0 || size > std::numeric_limits<int>::max())
        {
            throw std::runtime_error("Texture file is empty or has an unsupported size: " + path.string());
        }

        std::vector<unsigned char> bytes(static_cast<std::size_t>(size));
        file.seekg(0);
        if (!file.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(size)))
        {
            throw std::runtime_error("Could not read texture file: " + path.string());
        }
        return bytes;
    }
}

ImageData decodeImage(std::span<const unsigned char> encodedImage)
{
    if (encodedImage.empty() || !std::in_range<int>(encodedImage.size()))
    {
        throw std::invalid_argument("Encoded texture data is empty or has an unsupported size");
    }

    int width = 0;
    int height = 0;
    const std::unique_ptr<stbi_uc, decltype(&stbi_image_free)> pixels(
        stbi_load_from_memory(encodedImage.data(), static_cast<int>(encodedImage.size()),
                              &width, &height, nullptr, STBI_rgb_alpha),
        stbi_image_free);
    if (!pixels)
    {
        const char* reason = stbi_failure_reason();
        throw std::runtime_error(std::string("Could not decode texture image: ") +
                                 (reason ? reason : "unknown format or invalid data"));
    }

    const auto size = static_cast<std::size_t>(width) * height * 4;
    return {width, height, std::vector<unsigned char>(pixels.get(), pixels.get() + size)};
}

ImageData loadImage(const std::filesystem::path& path)
{
    return decodeImage(readImageFile(path));
}
