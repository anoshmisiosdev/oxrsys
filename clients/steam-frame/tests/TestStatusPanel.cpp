// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include <cstdlib>
#include <fstream>

#include "core/StatusPanel.h"

using namespace oxr::frame;

namespace
{
PanelStatus Streaming()
{
    PanelStatus s;
    s.phase = PanelStatus::Phase::Streaming;
    s.hostName = "OXRSys Runtime";
    s.hostAddress = "10.56.158.20";
    s.streamWidth = 3040;
    s.streamHeight = 1680;
    s.codec = "H.265";
    s.decoder = "H.265 on iris_driver";
    s.refreshHz = 72;
    s.framesPerSecond = 71.8;
    s.frameAgeMs = 14;
    s.receiveBufferKiB = 4096;
    return s;
}

size_t InkPixels(const TextImage& image, Color background)
{
    size_t count = 0;
    const auto& p = image.Pixels();
    for (size_t i = 0; i < p.size(); i += 4)
    {
        if (p[i] != background.r || p[i + 1] != background.g || p[i + 2] != background.b)
        {
            ++count;
        }
    }
    return count;
}

// Writes a binary PPM for eyeballing the layout (set OXRF_PANEL_PREVIEW_DIR).
void Preview(const TextImage& image, const char* name)
{
    const char* dir = std::getenv("OXRF_PANEL_PREVIEW_DIR");
    if (!dir)
    {
        return;
    }
    std::ofstream out(std::string(dir) + "/" + name + ".ppm", std::ios::binary);
    out << "P6\n" << image.Width() << " " << image.Height() << "\n255\n";
    const auto& p = image.Pixels();
    for (size_t i = 0; i < p.size(); i += 4)
    {
        out.put(static_cast<char>(p[i])).put(static_cast<char>(p[i + 1])).put(static_cast<char>(p[i + 2]));
    }
}
} // namespace

TEST_CASE("Every printable ASCII character has a glyph", "[panel]")
{
    for (char c = 32; c < 127; ++c)
    {
        if (c == '\\' || c == '`' || c == '{' || c == '}' || c == '$')
        {
            continue; // not used in panel text; drawn as '?'
        }
        INFO("char '" << c << "'");
        CHECK(TextImage::HasGlyph(c));
    }
}

TEST_CASE("Every character the panel can print has a glyph", "[panel]")
{
    PanelStatus searching;
    searching.phase = PanelStatus::Phase::Searching;
    searching.networks = {"wlan0 10.56.158.25/26", "usb0 10.86.200.233/29"};
    searching.receiveBufferKiB = 208;
    for (const PanelStatus& s : {searching, Streaming(), PanelStatus{}})
    {
        for (const PanelLine& line : StatusPanelLines(s))
        {
            for (char c : line.text)
            {
                INFO("line '" << line.text << "'");
                CHECK(TextImage::HasGlyph(c));
            }
        }
    }
}

TEST_CASE("Text is drawn, scaled and clipped safely", "[panel]")
{
    TextImage image(64, 32);
    const Color bg{0, 0, 0, 255};
    image.Clear(bg);
    const int end = image.DrawText(2, 2, "A", 2, Color{255, 255, 255, 255});
    CHECK(end == 2 + kGlyphAdvance * 2);
    // 'A' has 18 ink pixels in the 5x7 font -> 72 at scale 2
    CHECK(InkPixels(image, bg) == 72);
    // off-image and partially off-image text must not crash or write out of bounds
    image.DrawText(-50, -50, "HELLO WORLD", 3, Color{255, 0, 0, 255});
    image.DrawText(60, 30, "CLIPPED", 4, Color{255, 0, 0, 255});
    image.FillRect(-10, -10, 1000, 1000, bg);
    CHECK(InkPixels(image, bg) == 0);
    TextImage tiny(1, 1);
    tiny.DrawText(0, 0, "XYZ", 9, Color{1, 2, 3, 255});
    CHECK(TextImage::TextWidth("ABC", 2) == 36);
}

TEST_CASE("Health reflects frame rate, loss and keyframe requests", "[panel]")
{
    PanelStatus s = Streaming();
    CHECK(EvaluateHealth(s) == Health::Good);
    s.lostPerSecond = 0.5;
    CHECK(EvaluateHealth(s) == Health::Fair);
    s.lostPerSecond = 3;
    CHECK(EvaluateHealth(s) == Health::Poor);
    s = Streaming();
    s.framesPerSecond = 40;
    CHECK(EvaluateHealth(s) == Health::Poor);
    s = Streaming();
    s.keyframesPerSecond = 2;
    CHECK(EvaluateHealth(s) == Health::Poor);
    s = Streaming();
    s.receiveBufferKiB = 208;
    CHECK(EvaluateHealth(s) == Health::Fair);
    PanelStatus searching;
    searching.phase = PanelStatus::Phase::Searching;
    CHECK(EvaluateHealth(searching) == Health::Fair);
}

TEST_CASE("A small receive buffer shows the fix on the panel", "[panel]")
{
    PanelStatus s = Streaming();
    s.receiveBufferKiB = 208;
    bool sawFix = false;
    for (const PanelLine& line : StatusPanelLines(s))
    {
        sawFix |= line.text.find("rmem_max") != std::string::npos;
    }
    CHECK(sawFix);
    s.receiveBufferKiB = 4096;
    for (const PanelLine& line : StatusPanelLines(s))
    {
        CHECK(line.text.find("rmem_max") == std::string::npos);
    }
}

TEST_CASE("The panel renders for every phase", "[panel]")
{
    TextImage image(1024, 512);
    PanelStatus searching;
    searching.phase = PanelStatus::Phase::Searching;
    searching.networks = {"wlan0 10.56.158.25/26", "usb0 10.86.200.233/29"};
    RenderStatusPanel(searching, image);
    CHECK(InkPixels(image, Color{18, 20, 26, 235}) > 5000);
    Preview(image, "panel-searching");

    PanelStatus poor = Streaming();
    poor.framesPerSecond = 48.5;
    poor.lostPerSecond = 2.4;
    poor.keyframesPerSecond = 1.8;
    poor.lostTotal = 412;
    poor.fecRecoveredTotal = 1830;
    poor.reconnects = 3;
    poor.receiveBufferKiB = 208;
    RenderStatusPanel(poor, image);
    Preview(image, "panel-streaming-poor");

    RenderStatusPanel(Streaming(), image);
    Preview(image, "panel-streaming-good");

    RenderStatusPanel(PanelStatus{}, image);
    TextImage small(128, 64);
    RenderStatusPanel(Streaming(), small); // tiny canvases must not crash
}
