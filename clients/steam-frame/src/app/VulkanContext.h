// SPDX-License-Identifier: MPL-2.0
//
// Vulkan instance/device created through XR_KHR_vulkan_enable2, with the extensions needed to import
// the decoder's DMA-BUFs (external memory fd, dma-buf, DRM format modifiers, foreign queue family)
// and sample NV12 through a YCbCr conversion.

#pragma once

#include <vulkan/vulkan.h>
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>

#include <string>

namespace oxr::frame
{

struct VulkanContext
{
    VkInstance instance = VK_NULL_HANDLE;
    VkPhysicalDevice physicalDevice = VK_NULL_HANDLE;
    VkDevice device = VK_NULL_HANDLE;
    uint32_t queueFamily = 0;
    VkQueue queue = VK_NULL_HANDLE;
    VkCommandPool commandPool = VK_NULL_HANDLE;
    uint32_t apiVersion = 0;
    bool samplerYcbcr = false;

    PFN_vkGetMemoryFdPropertiesKHR getMemoryFdProperties = nullptr;

    bool Create(XrInstance xrInstance, XrSystemId systemId, std::string* error);
    void Destroy();

    // A memory type index satisfying both, or UINT32_MAX.
    uint32_t FindMemoryType(uint32_t typeBits, VkMemoryPropertyFlags required) const;
};

const char* VkResultName(VkResult result);

} // namespace oxr::frame
