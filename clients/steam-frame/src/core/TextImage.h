// SPDX-License-Identifier: MPL-2.0
//
// A tiny RGBA canvas with a built-in 5x7 pixel font, used for the in-headset status panel. No font
// files are needed on the device.

#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace oxr::frame
{

constexpr int kGlyphWidth = 5;
constexpr int kGlyphHeight = 7;
constexpr int kGlyphAdvance = 6; // one column of spacing

struct Color
{
    uint8_t r = 0, g = 0, b = 0, a = 255;
};

class TextImage
{
public:
    TextImage(int width, int height);

    int Width() const { return width_; }
    int Height() const { return height_; }
    // Tightly packed RGBA8, row 0 at the top.
    const std::vector<uint8_t>& Pixels() const { return pixels_; }

    void Clear(Color color);
    void FillRect(int x, int y, int w, int h, Color color);
    // Draws text with each font pixel scaled to `scale` x `scale` image pixels. Returns the x after
    // the last glyph. Characters without a glyph are drawn as '?'. Everything is clipped.
    int DrawText(int x, int y, const std::string& text, int scale, Color color);

    static int TextWidth(const std::string& text, int scale);
    static bool HasGlyph(char c);

private:
    void Plot(int x, int y, Color color);

    int width_;
    int height_;
    std::vector<uint8_t> pixels_;
};

} // namespace oxr::frame
