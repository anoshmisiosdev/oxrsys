// SPDX-License-Identifier: MPL-2.0
//
// The headset application: OpenXR session on the Steam Frame's SteamVR runtime (Vulkan), streaming
// session to the OXRSys host, hardware decode and rendering.

#pragma once

#include <atomic>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "AudioOutput.h"
#include "HudLayer.h"
#include "DecodeThread.h"
#include "StreamRenderer.h"
#include "VulkanContext.h"
#include "core/Handoff.h"
#include "core/Messages.h"
#include "core/RenderPoseStore.h"
#include "core/Session.h"
#include "core/StatusPanel.h"

namespace oxr::frame
{

struct AppOptions
{
    std::vector<std::string> hosts; // probed with unicast discovery (e.g. the Mac's USB/Wi-Fi IP)
    bool listenForBroadcasts = true;
    bool audio = true;
    // Keep showing the last frame (world-locked, re-posed by the compositor) while waiting for a
    // keyframe after packet loss; only a real outage goes black. 500 ms turned every loss into a
    // black flash.
    int64_t staleFrameTimeoutNs = 2'000'000'000;
};

class XrApp
{
public:
    explicit XrApp(AppOptions options);
    ~XrApp();

    int Run();
    void RequestExit() { exitRequested_ = true; }

private:
    bool InitXr(std::string* error);
    bool CreateActions(std::string* error);
    bool CreateSwapchains(std::string* error);
    void StartNetworking(uint32_t refreshRateHz);
    void StopNetworking();
    void PollEvents();
    void RunFrame();
    void SendTracking(XrTime time, const std::vector<XrView>& views, bool viewsValid);
    void UpdateCurrentFrame(int64_t nowNs);
    void Shutdown();
    void UpdateHud(int64_t nowNs);

    AppOptions options_;
    std::atomic<bool> exitRequested_{false};
    bool quit_ = false;

    // OpenXR
    XrInstance instance_ = XR_NULL_HANDLE;
    XrSystemId systemId_ = XR_NULL_SYSTEM_ID;
    std::string systemName_ = "Steam Frame";
    XrSession session_ = XR_NULL_HANDLE;
    XrSessionState sessionState_ = XR_SESSION_STATE_UNKNOWN;
    bool sessionRunning_ = false;
    XrSpace appSpace_ = XR_NULL_HANDLE;
    XrSpace viewSpace_ = XR_NULL_HANDLE;
    std::vector<XrViewConfigurationView> viewConfigs_;

    struct EyeSwapchain
    {
        XrSwapchain handle = XR_NULL_HANDLE;
        uint32_t width = 0;
        uint32_t height = 0;
        std::vector<VkImage> images;
    };
    EyeSwapchain swapchains_[2];
    VkFormat swapchainFormat_ = VK_FORMAT_UNDEFINED;

    // Input
    XrActionSet actionSet_ = XR_NULL_HANDLE;
    XrAction gripPose_ = XR_NULL_HANDLE, aimPose_ = XR_NULL_HANDLE, trigger_ = XR_NULL_HANDLE,
             squeeze_ = XR_NULL_HANDLE, thumbstick_ = XR_NULL_HANDLE, primary_ = XR_NULL_HANDLE,
             secondary_ = XR_NULL_HANDLE, menu_ = XR_NULL_HANDLE, thumbstickClick_ = XR_NULL_HANDLE;
    XrPath handPaths_[2] = {XR_NULL_PATH, XR_NULL_PATH};
    XrSpace gripSpaces_[2] = {XR_NULL_HANDLE, XR_NULL_HANDLE};
    XrSpace aimSpaces_[2] = {XR_NULL_HANDLE, XR_NULL_HANDLE};

    // Vulkan
    VulkanContext vk_;
    StreamRenderer renderer_;
    HudLayer hud_;
    TextImage hudImage_{HudLayer::kWidth, HudLayer::kHeight};
    bool hudToggled_ = false;           // user asked to keep it open while streaming
    std::atomic<int64_t> hudShowUntilNs_{0};
    int64_t lastHudUpdateNs_ = 0;
    bool leftStickDown_ = false;
    int64_t leftStickDownSinceNs_ = 0;
    bool leftStickHoldHandled_ = false;
    // per-second panel figures
    int64_t statsWindowStartNs_ = 0;
    uint64_t newFramesInWindow_ = 0;
    uint64_t lostAtWindowStart_ = 0;
    uint64_t keyframesAtWindowStart_ = 0;
    double panelFps_ = 0;
    double panelLostPerSecond_ = 0;
    double panelKeyframesPerSecond_ = 0;
    double frameAgeMs_ = 0;
    uint32_t announcedRefreshHz_ = 0;
    struct FrameSlot
    {
        VkCommandBuffer cmd = VK_NULL_HANDLE;
        VkFence fence = VK_NULL_HANDLE;
        uint64_t value = 0;
        bool submitted = false;
    };
    FrameSlot slots_[2];
    uint64_t frameCounter_ = 0;
    uint64_t gpuValue_ = 0;          // value of the newest submission
    uint64_t completedGpuValue_ = 0; // newest submission known to be finished
    int64_t networkRetryAfterNs_ = 0;

    // Streaming
    AccessUnitQueue accessUnits_{8};
    FrameMailbox<StreamFrame> mailbox_;
    RenderPoseStore poses_;
    TrackingPacketBuilder trackingBuilder_;
    std::unique_ptr<Session> network_;
    std::unique_ptr<DecodeThread> decode_;
    std::unique_ptr<AudioOutput> audio_;
    std::thread networkThread_;
    std::atomic<bool> networkRunning_{false};
    ParsedAnnounce announce_;
    std::atomic<bool> connected_{false};
    std::mutex announceMutex_;

    std::optional<StreamFrame> current_;
    uint64_t currentLastUse_ = 0;
    int64_t currentTakenNs_ = 0;
    int64_t previousShownUs_ = 0;
    bool currentHasPose_ = false;
    ReceivedRenderPose currentPose_;

    // Timing / status
    int64_t displayPeriodNs_ = 11'111'111;
    std::vector<int64_t> periodSamplesNs_;
    int framesWaited_ = 0;
    int64_t lastStatusNs_ = 0;
    uint64_t framesShown_ = 0;
};

} // namespace oxr::frame
