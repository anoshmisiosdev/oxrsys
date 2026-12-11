// SPDX-License-Identifier: MPL-2.0
//
// The in-headset status panel: what the client is doing and how well the stream is going, drawn
// into an RGBA image that the app shows as a floating quad.

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "TextImage.h"

namespace oxr::frame
{

struct PanelStatus
{
    enum class Phase
    {
        Starting,  // measuring the display before contacting the host
        Searching, // discovery running
        Streaming, // connected to a host
    };
    Phase phase = Phase::Starting;

    std::vector<std::string> networks; // "wlan0 10.56.158.25/26" while searching

    std::string hostName;
    std::string hostAddress;
    uint32_t streamWidth = 0;
    uint32_t streamHeight = 0;
    std::string codec;     // "H.265"
    std::string decoder;   // decoder status text
    uint32_t refreshHz = 0;
    double framesPerSecond = 0;    // new frames shown per second
    double frameAgeMs = 0;         // receive -> display of the current frame
    double lostPerSecond = 0;      // lost units per second
    double keyframesPerSecond = 0; // keyframe requests per second
    uint64_t lostTotal = 0;
    uint64_t fecRecoveredTotal = 0;
    uint64_t reconnects = 0;
    size_t receiveBufferKiB = 0;
    bool wiredLink = false; // streaming over the USB/wired link
};

enum class Health
{
    Good,
    Fair,
    Poor,
};

// Overall stream health shown by the panel's status dot.
Health EvaluateHealth(const PanelStatus& status);

// Receive buffers smaller than this drop packets on keyframe bursts.
constexpr size_t kMinGoodReceiveBufferKiB = 1024;

// Renders the panel into `image` (any size; designed for 1024x512).
void RenderStatusPanel(const PanelStatus& status, TextImage& image);

// The text lines of the panel body (exposed for tests).
struct PanelLine
{
    std::string text;
    Color color;
};
std::vector<PanelLine> StatusPanelLines(const PanelStatus& status);

} // namespace oxr::frame
