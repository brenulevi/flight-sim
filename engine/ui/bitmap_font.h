#pragma once

#include <array>
#include <string_view>
#include <glm/vec2.hpp>

// Built-in 5x7 monospace ASCII font. Lowercase uses uppercase glyphs.
class BitmapFont
{
public:
    using Glyph = std::array<unsigned char,7>;
    Glyph glyph(char character) const;
    glm::vec2 measure(std::string_view text, float scale = 1) const;
};
