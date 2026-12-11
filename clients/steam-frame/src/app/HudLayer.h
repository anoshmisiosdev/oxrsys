// SPDX-License-Identifier: MPL-2.0
//
// The in-headset status panel as an OpenXR quad layer: a TextImage uploaded into its own swapchain
// and shown head-locked in front of the user.

#pragma once

#include <vulkan/vulkan.h>
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>

#include <vector>

#include "VulkanContext.h"
#include "core/TextImage.h"

namespace oxr::frame
{

class HudLayer
{
public:
    static constexpr int kWidth = 1024;
    static constexpr int kHeight = 512;

    bool Init(XrSession session, VulkanContext* vk, VkFormat format);
    void Destroy();

    // Uploads the image (waits for the copy; call a few times per second at most).
    bool Upload(const TextImage& image);

    // Quad layer for xrEndFrame; valid until the next call. `space` is normally the VIEW space.
    const XrCompositionLayerBaseHeader* Layer(XrSpace space, bool streaming);

    bool Ready() const { return swapchain_ != XR_NULL_HANDLE && uploaded_; }

private:
    XrSwapchain swapchain_ = XR_NULL_HANDLE;
    std::vector<VkImage> images_;
    VulkanContext* vk_ = nullptr;
    bool swapRedBlue_ = false;
    bool uploaded_ = false;
    VkBuffer staging_ = VK_NULL_HANDLE;
    VkDeviceMemory stagingMemory_ = VK_NULL_HANDLE;
    void* stagingMapped_ = nullptr;
    VkCommandBuffer cmd_ = VK_NULL_HANDLE;
    VkFence fence_ = VK_NULL_HANDLE;
    XrCompositionLayerQuad quad_{XR_TYPE_COMPOSITION_LAYER_QUAD};
};

} // namespace oxr::frame
