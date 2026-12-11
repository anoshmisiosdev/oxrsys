// SPDX-License-Identifier: MPL-2.0

#include "HudLayer.h"

#include <cstring>

#include "core/Log.h"

namespace oxr::frame
{

bool HudLayer::Init(XrSession session, VulkanContext* vk, VkFormat format)
{
    vk_ = vk;
    swapRedBlue_ = format == VK_FORMAT_B8G8R8A8_SRGB || format == VK_FORMAT_B8G8R8A8_UNORM;

    XrSwapchainCreateInfo info{XR_TYPE_SWAPCHAIN_CREATE_INFO};
    info.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT | XR_SWAPCHAIN_USAGE_TRANSFER_DST_BIT;
    info.format = format;
    info.sampleCount = 1;
    info.width = kWidth;
    info.height = kHeight;
    info.faceCount = 1;
    info.arraySize = 1;
    info.mipCount = 1;
    if (XR_FAILED(xrCreateSwapchain(session, &info, &swapchain_)))
    {
        OXRF_LOGW("status panel: cannot create its swapchain (panel disabled)");
        swapchain_ = XR_NULL_HANDLE;
        return false;
    }
    uint32_t count = 0;
    xrEnumerateSwapchainImages(swapchain_, 0, &count, nullptr);
    std::vector<XrSwapchainImageVulkan2KHR> images(count, {XR_TYPE_SWAPCHAIN_IMAGE_VULKAN2_KHR});
    xrEnumerateSwapchainImages(swapchain_, count, &count, reinterpret_cast<XrSwapchainImageBaseHeader*>(images.data()));
    for (const auto& image : images)
    {
        images_.push_back(image.image);
    }

    const VkDeviceSize size = static_cast<VkDeviceSize>(kWidth) * kHeight * 4;
    VkBufferCreateInfo bufferInfo{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    bufferInfo.size = size;
    bufferInfo.usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
    bufferInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (vkCreateBuffer(vk_->device, &bufferInfo, nullptr, &staging_) != VK_SUCCESS)
    {
        return false;
    }
    VkMemoryRequirements requirements{};
    vkGetBufferMemoryRequirements(vk_->device, staging_, &requirements);
    VkMemoryAllocateInfo allocate{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocate.allocationSize = requirements.size;
    allocate.memoryTypeIndex = vk_->FindMemoryType(
        requirements.memoryTypeBits, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
    if (allocate.memoryTypeIndex == UINT32_MAX ||
        vkAllocateMemory(vk_->device, &allocate, nullptr, &stagingMemory_) != VK_SUCCESS ||
        vkBindBufferMemory(vk_->device, staging_, stagingMemory_, 0) != VK_SUCCESS ||
        vkMapMemory(vk_->device, stagingMemory_, 0, size, 0, &stagingMapped_) != VK_SUCCESS)
    {
        return false;
    }

    VkCommandBufferAllocateInfo cmdInfo{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    cmdInfo.commandPool = vk_->commandPool;
    cmdInfo.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cmdInfo.commandBufferCount = 1;
    VkFenceCreateInfo fenceInfo{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    return vkAllocateCommandBuffers(vk_->device, &cmdInfo, &cmd_) == VK_SUCCESS &&
           vkCreateFence(vk_->device, &fenceInfo, nullptr, &fence_) == VK_SUCCESS;
}

bool HudLayer::Upload(const TextImage& image)
{
    if (!swapchain_ || !stagingMapped_ || image.Width() != kWidth || image.Height() != kHeight)
    {
        return false;
    }
    const std::vector<uint8_t>& pixels = image.Pixels();
    auto* out = static_cast<uint8_t*>(stagingMapped_);
    if (swapRedBlue_)
    {
        for (size_t i = 0; i < pixels.size(); i += 4)
        {
            out[i] = pixels[i + 2];
            out[i + 1] = pixels[i + 1];
            out[i + 2] = pixels[i];
            out[i + 3] = pixels[i + 3];
        }
    }
    else
    {
        std::memcpy(out, pixels.data(), pixels.size());
    }

    uint32_t index = 0;
    XrSwapchainImageAcquireInfo acquire{XR_TYPE_SWAPCHAIN_IMAGE_ACQUIRE_INFO};
    if (XR_FAILED(xrAcquireSwapchainImage(swapchain_, &acquire, &index)))
    {
        return false;
    }
    XrSwapchainImageWaitInfo wait{XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
    wait.timeout = XR_INFINITE_DURATION;
    bool ok = XR_SUCCEEDED(xrWaitSwapchainImage(swapchain_, &wait)) && index < images_.size();
    if (ok)
    {
        VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
        begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        vkResetCommandBuffer(cmd_, 0);
        vkBeginCommandBuffer(cmd_, &begin);
        VkImageMemoryBarrier barrier{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
        barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        barrier.image = images_[index];
        barrier.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        barrier.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        barrier.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        barrier.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        vkCmdPipelineBarrier(cmd_, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr,
                             0, nullptr, 1, &barrier);
        VkBufferImageCopy copy{};
        copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        copy.imageExtent = {static_cast<uint32_t>(kWidth), static_cast<uint32_t>(kHeight), 1};
        vkCmdCopyBufferToImage(cmd_, staging_, images_[index], VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &copy);
        barrier.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        barrier.newLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL; // what OpenXR expects back
        barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        barrier.dstAccessMask = 0;
        vkCmdPipelineBarrier(cmd_, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, 0, 0,
                             nullptr, 0, nullptr, 1, &barrier);
        vkEndCommandBuffer(cmd_);
        VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
        submit.commandBufferCount = 1;
        submit.pCommandBuffers = &cmd_;
        vkResetFences(vk_->device, 1, &fence_);
        ok = vkQueueSubmit(vk_->queue, 1, &submit, fence_) == VK_SUCCESS &&
             vkWaitForFences(vk_->device, 1, &fence_, VK_TRUE, 1'000'000'000) == VK_SUCCESS;
    }
    XrSwapchainImageReleaseInfo release{XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO};
    xrReleaseSwapchainImage(swapchain_, &release);
    uploaded_ = uploaded_ || ok;
    return ok;
}

const XrCompositionLayerBaseHeader* HudLayer::Layer(XrSpace space, bool streaming)
{
    quad_ = XrCompositionLayerQuad{XR_TYPE_COMPOSITION_LAYER_QUAD};
    quad_.layerFlags = XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT;
    quad_.space = space;
    quad_.eyeVisibility = XR_EYE_VISIBILITY_BOTH;
    quad_.subImage.swapchain = swapchain_;
    quad_.subImage.imageRect = {{0, 0}, {kWidth, kHeight}};
    quad_.pose.orientation = {0, 0, 0, 1};
    // Centered while there is nothing else to look at; lower and smaller over the game.
    quad_.pose.position = streaming ? XrVector3f{0.0f, -0.28f, -1.3f} : XrVector3f{0.0f, -0.05f, -1.4f};
    quad_.size = streaming ? XrExtent2Df{0.66f, 0.33f} : XrExtent2Df{1.0f, 0.5f};
    return reinterpret_cast<const XrCompositionLayerBaseHeader*>(&quad_);
}

void HudLayer::Destroy()
{
    if (vk_ && vk_->device)
    {
        vkDeviceWaitIdle(vk_->device);
        if (fence_) vkDestroyFence(vk_->device, fence_, nullptr);
        if (stagingMemory_) vkFreeMemory(vk_->device, stagingMemory_, nullptr); // unmaps too
        if (staging_) vkDestroyBuffer(vk_->device, staging_, nullptr);
    }
    if (swapchain_) xrDestroySwapchain(swapchain_);
    *this = HudLayer{};
}

} // namespace oxr::frame
