// SPDX-License-Identifier: MPL-2.0
//
// Draws the decoded side-by-side stream into the two eye swapchains. Decoder CAPTURE buffers are
// imported zero-copy as VkImages (DMA-BUF, linear DRM modifier, NV12 as G8_B8R8_2PLANE_420) and
// sampled through an immutable BT.709 narrow-range YCbCr sampler.

#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "VulkanContext.h"
#include "core/ViewMath.h"
#include "decode/V4l2Decoder.h"

namespace oxr::frame
{

struct StreamImage
{
    VkImage image = VK_NULL_HANDLE;
    VkDeviceMemory memory[2] = {VK_NULL_HANDLE, VK_NULL_HANDLE};
    VkImageView view = VK_NULL_HANDLE;
    VkDescriptorSet descriptor = VK_NULL_HANDLE;
    uint32_t width = 0;
    uint32_t height = 0;
};

class StreamRenderer
{
public:
    bool Init(VulkanContext* context, VkFormat swapchainFormat, std::string* error);
    void Destroy();

    // Framebuffers for one eye's swapchain images.
    bool SetEyeTargets(int eye, const std::vector<VkImage>& images, uint32_t width, uint32_t height);

    // Imported image for a decoded frame (created on first use). nullptr if the import failed.
    // `key` must be unique per decoder instance + generation + buffer index.
    StreamImage* Import(uint64_t key, const DecodedFrame& frame);

    // Destroys imports whose key has the given prefix (decoder instance / generation retired).
    // Waits for the GPU first, so call rarely.
    void Retire(uint64_t keyMask, uint64_t keyValue);

    struct EyeDraw
    {
        uint32_t swapchainIndex = 0;
        IntRect viewport;
        UvRect uv;
    };
    // Records both eyes into `cmd`. `image` may be null (black).
    void Record(VkCommandBuffer cmd, StreamImage* image, const EyeDraw eyes[2]);

    bool ImportSupported() const { return importSupported_; }

private:
    bool CreatePipeline(std::string* error);
    bool CheckImportSupport();
    void DestroyImage(StreamImage& image);

    VulkanContext* vk_ = nullptr;
    VkFormat swapchainFormat_ = VK_FORMAT_UNDEFINED;
    bool srgbTarget_ = false;
    bool importSupported_ = false;
    bool linearChromaFilter_ = false;
    bool cositedX_ = false;
    bool disjointSupported_ = false;

    VkRenderPass renderPass_ = VK_NULL_HANDLE;
    VkSamplerYcbcrConversion conversion_ = VK_NULL_HANDLE;
    VkSampler sampler_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout setLayout_ = VK_NULL_HANDLE;
    VkDescriptorPool descriptorPool_ = VK_NULL_HANDLE;
    VkPipelineLayout pipelineLayout_ = VK_NULL_HANDLE;
    VkPipeline pipeline_ = VK_NULL_HANDLE;

    struct EyeTarget
    {
        uint32_t width = 0;
        uint32_t height = 0;
        std::vector<VkImage> images;
        std::vector<VkImageView> views;
        std::vector<VkFramebuffer> framebuffers;
    };
    EyeTarget eyes_[2];
    std::map<uint64_t, StreamImage> images_;
};

} // namespace oxr::frame
