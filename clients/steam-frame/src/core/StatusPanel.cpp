// SPDX-License-Identifier: MPL-2.0

#include "StatusPanel.h"

#include <algorithm>
#include <cstdarg>
#include <cstdio>

namespace oxr::frame
{
namespace
{
const Color kBackground{18, 20, 26, 235};
const Color kHeader{34, 38, 50, 255};
const Color kTitle{240, 240, 245, 255};
const Color kText{205, 210, 220, 255};
const Color kDim{130, 138, 152, 255};
const Color kGood{80, 200, 120, 255};
const Color kFair{240, 190, 60, 255};
const Color kPoor{235, 85, 75, 255};

#if defined(__GNUC__) || defined(__clang__)
__attribute__((format(printf, 1, 2)))
#endif
std::string Format(const char* format, ...)
{
    char text[160];
    va_list args;
    va_start(args, format);
    std::vsnprintf(text, sizeof(text), format, args);
    va_end(args);
    return text;
}

Color HealthColor(Health health)
{
    switch (health)
    {
    case Health::Good:
        return kGood;
    case Health::Fair:
        return kFair;
    case Health::Poor:
        return kPoor;
    }
    return kDim;
}
} // namespace

Health EvaluateHealth(const PanelStatus& s)
{
    if (s.phase != PanelStatus::Phase::Streaming)
    {
        return Health::Fair;
    }
    const double expected = s.refreshHz > 0 ? s.refreshHz : 72.0;
    if (s.framesPerSecond < expected * 0.6 || s.lostPerSecond >= 2.0 || s.keyframesPerSecond >= 1.5)
    {
        return Health::Poor;
    }
    if (s.framesPerSecond < expected * 0.93 || s.lostPerSecond > 0.0 || s.keyframesPerSecond > 0.0 ||
        (s.receiveBufferKiB > 0 && s.receiveBufferKiB < kMinGoodReceiveBufferKiB))
    {
        return Health::Fair;
    }
    return Health::Good;
}

std::vector<PanelLine> StatusPanelLines(const PanelStatus& s)
{
    std::vector<PanelLine> lines;
    switch (s.phase)
    {
    case PanelStatus::Phase::Starting:
        lines.push_back({"Starting: measuring the headset's display...", kText});
        break;
    case PanelStatus::Phase::Searching:
        lines.push_back({"Looking for OXRSys on your networks...", kText});
        if (s.networks.empty())
        {
            lines.push_back({"  no network connection", kPoor});
        }
        for (const std::string& network : s.networks)
        {
            lines.push_back({"  " + network, kDim});
        }
        lines.push_back({"", kText});
        lines.push_back({"Start OXRSys on the Mac (network / Wi-Fi mode).", kDim});
        lines.push_back({"Both devices must share a network that allows", kDim});
        lines.push_back({"device-to-device traffic (hotspot or USB link).", kDim});
        break;
    case PanelStatus::Phase::Streaming:
    {
        lines.push_back({"Host: " + (s.hostName.empty() ? std::string("OXRSys") : s.hostName) + "  (" + s.hostAddress +
                             (s.wiredLink ? ", USB/wired)" : ", Wi-Fi)"),
                         kText});
        lines.push_back({Format("Stream: %ux%u ", s.streamWidth, s.streamHeight) + s.codec +
                             Format("  @ %u Hz", s.refreshHz),
                         kText});
        const double expected = s.refreshHz > 0 ? s.refreshHz : 72.0;
        lines.push_back({Format("Frames: %.1f / %.0f per second   age %.0f ms", s.framesPerSecond, expected,
                                s.frameAgeMs),
                         s.framesPerSecond >= expected * 0.93 ? kGood : (s.framesPerSecond >= expected * 0.6 ? kFair : kPoor)});
        lines.push_back({Format("Loss: %.1f/s   keyframe requests: %.1f/s", s.lostPerSecond, s.keyframesPerSecond),
                         s.lostPerSecond == 0.0 && s.keyframesPerSecond == 0.0 ? kGood
                         : s.lostPerSecond < 2.0                               ? kFair
                                                                               : kPoor});
        lines.push_back({Format("Totals: %.0f lost, %.0f repaired by FEC, %.0f reconnects", static_cast<double>(s.lostTotal),
                                static_cast<double>(s.fecRecoveredTotal), static_cast<double>(s.reconnects)),
                         kDim});
        lines.push_back({"Decoder: " + s.decoder, kDim});
        break;
    }
    }
    if (s.phase == PanelStatus::Phase::Streaming && !s.wiredLink && s.lostPerSecond >= 2.0)
    {
        lines.push_back({"", kText});
        lines.push_back({"Heavy Wi-Fi loss: plug the Frame into the Mac (USB-C)", kFair});
        lines.push_back({"for a wired link, or lower the bitrate in OXRSys.", kFair});
    }
    if (s.receiveBufferKiB > 0 && s.receiveBufferKiB < kMinGoodReceiveBufferKiB)
    {
        lines.push_back({"", kText});
        lines.push_back({Format("Network buffer only %.0f KiB: keyframes will drop.", static_cast<double>(s.receiveBufferKiB)),
                         kFair});
        lines.push_back({"Fix: sudo sysctl -w net.core.rmem_max=8388608", kFair});
    }
    return lines;
}

void RenderStatusPanel(const PanelStatus& status, TextImage& image)
{
    image.Clear(kBackground);
    const int width = image.Width();
    const int header = std::max(48, image.Height() / 8);
    image.FillRect(0, 0, width, header, kHeader);

    const int titleScale = std::max(1, header / 12);
    const int titleY = (header - kGlyphHeight * titleScale) / 2;
    image.DrawText(24, titleY, "OXRSys  Steam Frame", titleScale, kTitle);

    // Health dot on the right of the header.
    const Health health = EvaluateHealth(status);
    const int dot = header / 2;
    image.FillRect(width - 24 - dot, (header - dot) / 2, dot, dot, HealthColor(health));

    const int scale = std::max(1, image.Height() / 170);
    const int lineHeight = (kGlyphHeight + 4) * scale;
    int y = header + lineHeight / 2;
    for (const PanelLine& line : StatusPanelLines(status))
    {
        if (y + kGlyphHeight * scale > image.Height())
        {
            break;
        }
        image.DrawText(24, y, line.text, scale, line.color);
        y += lineHeight;
    }
}

} // namespace oxr::frame
