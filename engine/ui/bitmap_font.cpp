#include "bitmap_font.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace
{
    using Glyph = BitmapFont::Glyph;
    constexpr std::array<Glyph, 26> letters{{
        {14,17,17,31,17,17,17}, {30,17,17,30,17,17,30}, {14,17,16,16,16,17,14},
        {30,17,17,17,17,17,30}, {31,16,16,30,16,16,31}, {31,16,16,30,16,16,16},
        {14,17,16,23,17,17,15}, {17,17,17,31,17,17,17}, {14,4,4,4,4,4,14},
        {7,2,2,2,18,18,12}, {17,18,20,24,20,18,17}, {16,16,16,16,16,16,31},
        {17,27,21,21,17,17,17}, {17,25,21,19,17,17,17}, {14,17,17,17,17,17,14},
        {30,17,17,30,16,16,16}, {14,17,17,17,21,18,13}, {30,17,17,30,20,18,17},
        {15,16,16,14,1,1,30}, {31,4,4,4,4,4,4}, {17,17,17,17,17,17,14},
        {17,17,17,17,17,10,4}, {17,17,17,21,21,21,10}, {17,17,10,4,10,17,17},
        {17,17,10,4,4,4,4}, {31,1,2,4,8,16,31},
    }};
    constexpr std::array<Glyph, 10> digits{{
        {14,17,19,21,25,17,14}, {4,12,4,4,4,4,14}, {14,17,1,2,4,8,31},
        {30,1,1,14,1,1,30}, {2,6,10,18,31,2,2}, {31,16,16,30,1,1,30},
        {14,16,16,30,17,17,14}, {31,1,2,4,8,8,8}, {14,17,17,14,17,17,14},
        {14,17,17,15,1,1,14},
    }};

    Glyph lookup(char character)
    {
        if (character >= 'a' && character <= 'z') character -= 'a'-'A';
        if (character >= 'A' && character <= 'Z') return letters[character - 'A'];
        if (character >= '0' && character <= '9') return digits[character - '0'];
        switch (character)
        {
        case '+': return {0, 4, 4, 31, 4, 4, 0};
        case '-': return {0, 0, 0, 31, 0, 0, 0};
        case '.': return {0, 0, 0, 0, 0, 6, 6};
        case '/': return {1, 1, 2, 4, 8, 16, 16};
        case '%': return {24, 25, 2, 4, 8, 19, 3};
        case ':': return {0,6,6,0,6,6,0};
        case ',': return {0,0,0,0,6,6,4};
        case '!': return {4,4,4,4,4,0,4};
        case '?': return {14,17,1,2,4,0,4};
        case '(': return {2,4,8,8,8,4,2};
        case ')': return {8,4,2,2,2,4,8};
        case '[': return {14,8,8,8,8,8,14};
        case ']': return {14,2,2,2,2,2,14};
        case '_': return {0,0,0,0,0,0,31};
        case '=': return {0,31,0,31,0,0,0};
        case '*': return {0,21,14,31,14,21,0};
        case '<': return {1,2,4,8,4,2,1};
        case '>': return {16,8,4,2,4,8,16};
        case '"': return {10,10,10,0,0,0,0};
        case '\'': return {4,4,8,0,0,0,0};
        case '\\': return {16,16,8,4,2,1,1};
        case ';': return {0,6,6,0,6,6,4};
        case '|': return {4,4,4,4,4,4,4};
        case '#': return {10,31,10,10,31,10,0};
        case '$': return {4,15,20,14,5,30,4};
        case '&': return {12,18,20,8,21,18,13};
        case '@': return {14,17,23,21,23,16,14};
        case '^': return {4,10,17,0,0,0,0};
        case '`': return {8,4,2,0,0,0,0};
        case '~': return {0,0,9,22,0,0,0};
        case '{': return {2,4,4,8,4,4,2};
        case '}': return {8,4,4,2,4,4,8};
        case ' ': return {};
        default: return {14,17,1,2,4,0,4};
        }
    }

}
BitmapFont::Glyph BitmapFont::glyph(char character) const { return lookup(character); }
glm::vec2 BitmapFont::measure(std::string_view text, float scale) const
{
    if (!std::isfinite(scale) || scale <= 0) throw std::invalid_argument("Text scale must be positive");
    if (text.empty()) return {0,0};
    std::size_t columns=0, maximum=0, lines=1;
    for (char c : text)
    {
        if (c == '\n') { maximum=std::max(maximum,columns); columns=0; ++lines; }
        else ++columns;
    }
    maximum=std::max(maximum,columns);
    return {maximum ? (6.0f*maximum-1)*scale : 0.0f,(8.0f*lines-1)*scale};
}
