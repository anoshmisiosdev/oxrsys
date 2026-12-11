// SPDX-License-Identifier: MPL-2.0

#include "StreamRenderer.h"

#include <linux/videodev2.h>
#include <unistd.h>

#include <algorithm>
#include <cstring>

#include "core/Log.h"
#include "stream_frag.h"
#include "stream_vert.h"

namespace oxr::frame
{
namespace
{
constexpr VkFormat kNv12 = VK_FORMAT_G8_B8R8_2PLANE_420_UNORM;
constexpr uint64_t kDrmFormatModLinear = 0;
constexpr uint32_t kMaxImports = 96;

bool IsSrgb(VkFormat format)
{
    switch (format)
    {
    case VK_FORMAT_R8G8B8A8_SRGB:
    case VK_FORMAT_B8G8R8A8_SRGB:
    case VK_FORMAT_A8B8G8R8_SRGB_PACK32:
        return true;
    default:
        return false;
    }
}

struct PushConstants
{
    float uvRect[4];
    float params[4];
};

VkShaderModule CreateShader(VkDevice device, const uint32_t* code, size_t bytes)
{
    VkShaderModuleCreateInfo info{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    info.codeSize = bytes;
    info.pCode = code;
    VkShaderModule module = VK_NULL_HANDLE;
    vkCreateShaderModule(device, &info, nullptr, &module);
    return module;
}
} // namespace

bool StreamRenderer::CheckImportSupport()
{
    // The linear modifier must be importable for sampling with a YCbCr conversion.
    VkDrmFormatModifierPropertiesListEXT modifierList{VK_STRUCTURE_TYPE_DRM_FORMAT_MODIFIER_PROPERTIES_LIST_EXT};
    VkFormatProperties2 formatProperties{VK_STRUCTURE_TYPE_FORMAT_PROPERTIES_2};
    formatProperties.pNext = &modifierList;
    vkGetPhysicalDeviceFormatProperties2(vk_->physicalDevice, kNv12, &formatProperties);
    std::vector<VkDrmFormatModifierPropertiesEXT> modifiers(modifierList.drmFormatModifierCount);
    modifierList.pDrmFormatModifierProperties = modifiers.data();
    vkGetPhysicalDeviceFormatProperties2(vk_->physicalDevice, kNv12, &formatProperties);

    const VkDrmFormatModifierPropertiesEXT* linear = nullptr;
    for (const auto& modifier : modifiers)
    {
        if (modifier.drmFormatModifier == kDrmFormatModLinear)
        {
            linear = &modifier;
        }
    }
    if (!linear)
    {
        OXRF_LOGE("NV12 with the linear DRM modifier is not supported by this GPU");
        return false;
    }
    const VkFormatFeatureFlags features = linear->drmFormatModifierTilingFeatures;
    if (!(features & VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT) ||
        !(features & (VK_FORMAT_FEATURE_MIDPOINT_CHROMA_SAMPLES_BIT |
                      VK_FORMAT_FEATURE_COSITED_CHROMA_SAMPLES_BIT)))
    {
        OXRF_LOGE("linear NV12 cannot be sampled with a YCbCr conversion (features 0x%x)", features);
        return false;
    }
    cositedX_ = (features & VK_FORMAT_FEATURE_COSITED_CHROMA_SAMPLES_BIT) != 0;
    linearChromaFilter_ =
        (features & VK_FORMAT_FEATURE_SAMPLED_IMAGE_YCBCR_CONVERSION_LINEAR_FILTER_BIT) != 0;
    disjointSupported_ = (features & VK_FORMAT_FEATURE_DISJOINT_BIT) != 0;

    // External DMA-BUF import for this format/modifier.
    VkPhysicalDeviceImageDrmFormatModifierInfoEXT modifierInfo{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_IMAGE_DRM_FORMAT_MODIFIER_INFO_EXT};
    modifierInfo.drmFormatModifier = kDrmFormatModLinear;
    modifierInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    VkPhysicalDeviceExternalImageFormatInfo externalInfo{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_EXTERNAL_IMAGE_FORMAT_INFO};
    externalInfo.pNext = &modifierInfo;
    externalInfo.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT;
    VkPhysicalDeviceImageFormatInfo2 imageInfo{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_IMAGE_FORMAT_INFO_2};
    imageInfo.pNext = &externalInfo;
    imageInfo.format = kNv12;
    imageInfo.type = VK_IMAGE_TYPE_2D;
    imageInfo.tiling = VK_IMAGE_TILING_DRM_FORMAT_MODIFIER_EXT;
    imageInfo.usage = VK_IMAGE_USAGE_SAMPLED_BIT;
    VkExternalImageFormatProperties externalProperties{VK_STRUCTURE_TYPE_EXTERNAL_IMAGE_FORMAT_PROPERTIES};
    VkImageFormatProperties2 imageProperties{VK_STRUCTURE_TYPE_IMAGE_FORMAT_PROPERTIES_2};
    imageProperties.pNext = &externalProperties;
    if (vkGetPhysicalDeviceImageFormatProperties2(vk_->physicalDevice, &imageInfo, &imageProperties) !=
            VK_SUCCESS ||
        !(externalProperties.externalMemoryProperties.externalMemoryFeatures &
          VK_EXTERNAL_MEMORY_FEATURE_IMPORTABLE_BIT))
    {
        OXRF_LOGE("NV12 DMA-BUF images cannot be imported on this GPU");
        return false;
    }
    OXRF_LOGI("NV12 import: chroma %s, %s filter, disjoint %s", cositedX_ ? "cosited" : "midpoint",
              linearChromaFilter_ ? "linear" : "nearest", disjointSupported_ ? "yes" : "no");
    return true;
}

bool StreamRenderer::Init(VulkanContext* context, VkFormat swapchainFormat, std::string* error)
{
    vk_ = context;
    swapchainFormat_ = swapchainFormat;
    srgbTarget_ = IsSrgb(swapchainFormat);
    importSupported_ = CheckImportSupport();

    VkAttachmentDescription color{};
    color.format = swapchainFormat;
    color.samples = VK_SAMPLE_COUNT_1_BIT;
    color.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    color.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    color.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    color.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    color.finalLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL; // what OpenXR expects back
    VkAttachmentReference reference{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    VkSubpassDescription subpass{};
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachmentCount = 1;
    subpass.pColorAttachments = &reference;
    VkSubpassDependency dependency{};
    dependency.srcSubpass = VK_SUBPASS_EXTERNAL;
    dependency.dstSubpass = 0;
    dependency.srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    dependency.dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    dependency.dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    VkRenderPassCreateInfo passInfo{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
    passInfo.attachmentCount = 1;
    passInfo.pAttachments = &color;
    passInfo.subpassCount = 1;
    passInfo.pSubpasses = &subpass;
    passInfo.dependencyCount = 1;
    passInfo.pDependencies = &dependency;
    if (vkCreateRenderPass(vk_->device, &passInfo, nullptr, &renderPass_) != VK_SUCCESS)
    {
        *error = "vkCreateRenderPass failed";
        return false;
    }
    if (!importSupported_)
    {
        return true; // renders black; the reason was logged
    }
    return CreatePipeline(error);
}

bool StreamRenderer::CreatePipeline(std::string* error)
{
    VkSamplerYcbcrConversionCreateInfo conversionInfo{VK_STRUCTURE_TYPE_SAMPLER_YCBCR_CONVERSION_CREATE_INFO};
    conversionInfo.format = kNv12;
    conversionInfo.ycbcrModel = VK_SAMPLER_YCBCR_MODEL_CONVERSION_YCBCR_709;
    conversionInfo.ycbcrRange = VK_SAMPLER_YCBCR_RANGE_ITU_NARROW;
    conversionInfo.components = {VK_COMPONENT_SWIZZLE_IDENTITY, VK_COMPONENT_SWIZZLE_IDENTITY,
                                 VK_COMPONENT_SWIZZLE_IDENTITY, VK_COMPONENT_SWIZZLE_IDENTITY};
    // H.264/H.265 default chroma location: horizontally co-sited, vertically between rows.
    conversionInfo.xChromaOffset = cositedX_ ? VK_CHROMA_LOCATION_COSITED_EVEN : VK_CHROMA_LOCATION_MIDPOINT;
    conversionInfo.yChromaOffset = VK_CHROMA_LOCATION_MIDPOINT;
    conversionInfo.chromaFilter = linearChromaFilter_ ? VK_FILTER_LINEAR : VK_FILTER_NEAREST;
    if (vkCreateSamplerYcbcrConversion(vk_->device, &conversionInfo, nullptr, &conversion_) != VK_SUCCESS)
    {
        *error = "vkCreateSamplerYcbcrConversion failed";
        return false;
    }

    VkSamplerYcbcrConversionInfo conversionUse{VK_STRUCTURE_TYPE_SAMPLER_YCBCR_CONVERSION_INFO};
    conversionUse.conversion = conversion_;
    VkSamplerCreateInfo samplerInfo{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    samplerInfo.pNext = &conversionUse;
    samplerInfo.magFilter = linearChromaFilter_ ? VK_FILTER_LINEAR : VK_FILTER_NEAREST;
    samplerInfo.minFilter = samplerInfo.magFilter;
    samplerInfo.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    samplerInfo.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    samplerInfo.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    samplerInfo.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    samplerInfo.borderColor = VK_BORDER_COLOR_FLOAT_OPAQUE_BLACK;
    if (vkCreateSampler(vk_->device, &samplerInfo, nullptr, &sampler_) != VK_SUCCESS)
    {
        *error = "vkCreateSampler failed";
        return false;
    }

    VkDescriptorSetLayoutBinding binding{};
    binding.binding = 0;
    binding.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    binding.descriptorCount = 1;
    binding.stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    binding.pImmutableSamplers = &sampler_; // required for YCbCr conversion samplers
    VkDescriptorSetLayoutCreateInfo layoutInfo{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    layoutInfo.bindingCount = 1;
    layoutInfo.pBindings = &binding;
    if (vkCreateDescriptorSetLayout(vk_->device, &layoutInfo, nullptr, &setLayout_) != VK_SUCCESS)
    {
        *error = "vkCreateDescriptorSetLayout failed";
        return false;
    }

    // YCbCr samplers may consume several descriptors each; size generously.
    VkDescriptorPoolSize poolSize{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, kMaxImports * 3};
    VkDescriptorPoolCreateInfo poolInfo{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    poolInfo.flags = VK_DESCRIPTOR_POOL_CREATE_FREE_DESCRIPTOR_SET_BIT;
    poolInfo.maxSets = kMaxImports;
    poolInfo.poolSizeCount = 1;
    poolInfo.pPoolSizes = &poolSize;
    if (vkCreateDescriptorPool(vk_->device, &poolInfo, nullptr, &descriptorPool_) != VK_SUCCESS)
    {
        *error = "vkCreateDescriptorPool failed";
        return false;
    }

    VkPushConstantRange push{VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0,
                             sizeof(PushConstants)};
    VkPipelineLayoutCreateInfo pipelineLayoutInfo{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    pipelineLayoutInfo.setLayoutCount = 1;
    pipelineLayoutInfo.pSetLayouts = &setLayout_;
    pipelineLayoutInfo.pushConstantRangeCount = 1;
    pipelineLayoutInfo.pPushConstantRanges = &push;
    if (vkCreatePipelineLayout(vk_->device, &pipelineLayoutInfo, nullptr, &pipelineLayout_) != VK_SUCCESS)
    {
        *error = "vkCreatePipelineLayout failed";
        return false;
    }

    VkShaderModule vert = CreateShader(vk_->device, kStream_vert, sizeof(kStream_vert));
    VkShaderModule frag = CreateShader(vk_->device, kStream_frag, sizeof(kStream_frag));
    VkPipelineShaderStageCreateInfo stages[2]{};
    stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
    stages[0].module = vert;
    stages[0].pName = "main";
    stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
    stages[1].module = frag;
    stages[1].pName = "main";

    VkPipelineVertexInputStateCreateInfo vertexInput{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    VkPipelineInputAssemblyStateCreateInfo assembly{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
    assembly.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPipelineViewportStateCreateInfo viewport{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
    viewport.viewportCount = 1;
    viewport.scissorCount = 1;
    VkPipelineRasterizationStateCreateInfo raster{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
    raster.polygonMode = VK_POLYGON_MODE_FILL;
    raster.cullMode = VK_CULL_MODE_NONE;
    raster.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
    raster.lineWidth = 1.0f;
    VkPipelineMultisampleStateCreateInfo multisample{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
    multisample.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
    VkPipelineColorBlendAttachmentState blendAttachment{};
    blendAttachment.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                                     VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    VkPipelineColorBlendStateCreateInfo blend{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
    blend.attachmentCount = 1;
    blend.pAttachments = &blendAttachment;
    const VkDynamicState dynamicStates[] = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dynamic{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
    dynamic.dynamicStateCount = 2;
    dynamic.pDynamicStates = dynamicStates;

    VkGraphicsPipelineCreateInfo pipelineInfo{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
    pipelineInfo.stageCount = 2;
    pipelineInfo.pStages = stages;
    pipelineInfo.pVertexInputState = &vertexInput;
    pipelineInfo.pInputAssemblyState = &assembly;
    pipelineInfo.pViewportState = &viewport;
    pipelineInfo.pRasterizationState = &raster;
    pipelineInfo.pMultisampleState = &multisample;
    pipelineInfo.pColorBlendState = &blend;
    pipelineInfo.pDynamicState = &dynamic;
    pipelineInfo.layout = pipelineLayout_;
    pipelineInfo.renderPass = renderPass_;
    const VkResult result =
        vkCreateGraphicsPipelines(vk_->device, VK_NULL_HANDLE, 1, &pipelineInfo, nullptr, &pipeline_);
    vkDestroyShaderModule(vk_->device, vert, nullptr);
    vkDestroyShaderModule(vk_->device, frag, nullptr);
    if (result != VK_SUCCESS)
    {
        *error = std::string("vkCreateGraphicsPipelines failed: ") + VkResultName(result);
        return false;
    }
    return true;
}

bool StreamRenderer::SetEyeTargets(int eye, const std::vector<VkImage>& images, uint32_t width,
                                   uint32_t height)
{
    EyeTarget& target = eyes_[eye];
    target.width = width;
    target.height = height;
    target.images = images;
    for (VkImage image : images)
    {
        VkImageViewCreateInfo viewInfo{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        viewInfo.image = image;
        viewInfo.viewType = VK_IMAGE_VIEW_TYPE_2D;
        viewInfo.format = swapchainFormat_;
        viewInfo.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        VkImageView view = VK_NULL_HANDLE;
        if (vkCreateImageView(vk_->device, &viewInfo, nullptr, &view) != VK_SUCCESS)
        {
            return false;
        }
        target.views.push_back(view);
        VkFramebufferCreateInfo framebufferInfo{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
        framebufferInfo.renderPass = renderPass_;
        framebufferInfo.attachmentCount = 1;
        framebufferInfo.pAttachments = &view;
        framebufferInfo.width = width;
        framebufferInfo.height = height;
        framebufferInfo.layers = 1;
        VkFramebuffer framebuffer = VK_NULL_HANDLE;
        if (vkCreateFramebuffer(vk_->device, &framebufferInfo, nullptr, &framebuffer) != VK_SUCCESS)
        {
            return false;
        }
        target.framebuffers.push_back(framebuffer);
    }
    return true;
}

StreamImage* StreamRenderer::Import(uint64_t key, const DecodedFrame& frame)
{
    if (!importSupported_ || !pipeline_)
    {
        return nullptr;
    }
    auto existing = images_.find(key);
    if (existing != images_.end())
    {
        return existing->second.image ? &existing->second : nullptr;
    }
    if (images_.size() >= kMaxImports)
    {
        OXRF_LOGE("too many imported decoder buffers (%zu); not importing more", images_.size());
        return nullptr;
    }
    StreamImage& out = images_[key]; // a failed import stays as an empty entry (no retries)
    const bool disjoint = frame.pixelFormat == V4L2_PIX_FMT_NV12M;
    if (disjoint && !disjointSupported_)
    {
        OXRF_LOGE("the decoder produced two-plane NV12M but this GPU cannot import disjoint NV12");
        return nullptr;
    }
    if ((frame.allocWidth & 1) || (frame.allocHeight & 1))
    {
        OXRF_LOGE("odd NV12 allocation %ux%u cannot be imported", frame.allocWidth, frame.allocHeight);
        return nullptr;
    }

    VkSubresourceLayout planes[2]{};
    planes[0].offset = frame.luma.offset;
    planes[0].rowPitch = frame.luma.pitch;
    planes[1].offset = frame.chroma.offset;
    planes[1].rowPitch = frame.chroma.pitch;
    VkImageDrmFormatModifierExplicitCreateInfoEXT explicitModifier{
        VK_STRUCTURE_TYPE_IMAGE_DRM_FORMAT_MODIFIER_EXPLICIT_CREATE_INFO_EXT};
    explicitModifier.drmFormatModifier = kDrmFormatModLinear;
    explicitModifier.drmFormatModifierPlaneCount = 2;
    explicitModifier.pPlaneLayouts = planes;
    VkExternalMemoryImageCreateInfo externalImage{VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_IMAGE_CREATE_INFO};
    externalImage.pNext = &explicitModifier;
    externalImage.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT;
    VkImageCreateInfo imageInfo{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
    imageInfo.pNext = &externalImage;
    imageInfo.flags = disjoint ? VK_IMAGE_CREATE_DISJOINT_BIT : 0;
    imageInfo.imageType = VK_IMAGE_TYPE_2D;
    imageInfo.format = kNv12;
    imageInfo.extent = {frame.allocWidth, frame.allocHeight, 1};
    imageInfo.mipLevels = 1;
    imageInfo.arrayLayers = 1;
    imageInfo.samples = VK_SAMPLE_COUNT_1_BIT;
    imageInfo.tiling = VK_IMAGE_TILING_DRM_FORMAT_MODIFIER_EXT;
    imageInfo.usage = VK_IMAGE_USAGE_SAMPLED_BIT;
    imageInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    imageInfo.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    VkResult result = vkCreateImage(vk_->device, &imageInfo, nullptr, &out.image);
    if (result != VK_SUCCESS)
    {
        OXRF_LOGE("vkCreateImage(NV12 dma-buf) failed: %s", VkResultName(result));
        out.image = VK_NULL_HANDLE;
        return nullptr;
    }

    auto importPlaneMemory = [&](int fd, VkImageAspectFlagBits planeAspect, VkDeviceMemory* memory) -> bool {
        VkMemoryFdPropertiesKHR fdProperties{VK_STRUCTURE_TYPE_MEMORY_FD_PROPERTIES_KHR};
        if (vk_->getMemoryFdProperties(vk_->device, VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT, fd,
                                       &fdProperties) != VK_SUCCESS)
        {
            OXRF_LOGE("vkGetMemoryFdPropertiesKHR failed");
            return false;
        }
        VkImagePlaneMemoryRequirementsInfo planeRequirements{
            VK_STRUCTURE_TYPE_IMAGE_PLANE_MEMORY_REQUIREMENTS_INFO};
        planeRequirements.planeAspect = planeAspect;
        VkImageMemoryRequirementsInfo2 requirementsInfo{VK_STRUCTURE_TYPE_IMAGE_MEMORY_REQUIREMENTS_INFO_2};
        requirementsInfo.pNext = disjoint ? &planeRequirements : nullptr;
        requirementsInfo.image = out.image;
        VkMemoryDedicatedRequirements dedicated{VK_STRUCTURE_TYPE_MEMORY_DEDICATED_REQUIREMENTS};
        VkMemoryRequirements2 requirements{VK_STRUCTURE_TYPE_MEMORY_REQUIREMENTS_2};
        requirements.pNext = &dedicated;
        vkGetImageMemoryRequirements2(vk_->device, &requirementsInfo, &requirements);

        const uint32_t typeIndex = vk_->FindMemoryType(
            requirements.memoryRequirements.memoryTypeBits & fdProperties.memoryTypeBits, 0);
        if (typeIndex == UINT32_MAX)
        {
            OXRF_LOGE("no memory type can hold the imported DMA-BUF");
            return false;
        }
        const off_t fdSize = ::lseek(fd, 0, SEEK_END);
        const int owned = ::dup(fd); // Vulkan takes ownership of the fd on success
        if (owned < 0)
        {
            return false;
        }
        VkImportMemoryFdInfoKHR importInfo{VK_STRUCTURE_TYPE_IMPORT_MEMORY_FD_INFO_KHR};
        importInfo.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT;
        importInfo.fd = owned;
        VkMemoryDedicatedAllocateInfo dedicatedInfo{VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO};
        dedicatedInfo.image = disjoint ? VK_NULL_HANDLE : out.image;
        importInfo.pNext = disjoint ? nullptr : &dedicatedInfo;
        VkMemoryAllocateInfo allocateInfo{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
        allocateInfo.pNext = &importInfo;
        allocateInfo.allocationSize = std::max<VkDeviceSize>(requirements.memoryRequirements.size,
                                                             fdSize > 0 ? static_cast<VkDeviceSize>(fdSize) : 0);
        allocateInfo.memoryTypeIndex = typeIndex;
        const VkResult allocated = vkAllocateMemory(vk_->device, &allocateInfo, nullptr, memory);
        if (allocated != VK_SUCCESS)
        {
            ::close(owned); // still ours on failure
            OXRF_LOGE("DMA-BUF import failed: %s", VkResultName(allocated));
            return false;
        }
        return true;
    };

    bool ok = false;
    if (disjoint)
    {
        ok = importPlaneMemory(frame.luma.dmabufFd, VK_IMAGE_ASPECT_PLANE_0_BIT, &out.memory[0]) &&
             importPlaneMemory(frame.chroma.dmabufFd, VK_IMAGE_ASPECT_PLANE_1_BIT, &out.memory[1]);
        if (ok)
        {
            VkBindImagePlaneMemoryInfo planeBind[2]{};
            VkBindImageMemoryInfo bind[2]{};
            for (int i = 0; i < 2; ++i)
            {
                planeBind[i].sType = VK_STRUCTURE_TYPE_BIND_IMAGE_PLANE_MEMORY_INFO;
                planeBind[i].planeAspect = i == 0 ? VK_IMAGE_ASPECT_PLANE_0_BIT : VK_IMAGE_ASPECT_PLANE_1_BIT;
                bind[i].sType = VK_STRUCTURE_TYPE_BIND_IMAGE_MEMORY_INFO;
                bind[i].pNext = &planeBind[i];
                bind[i].image = out.image;
                bind[i].memory = out.memory[i];
            }
            ok = vkBindImageMemory2(vk_->device, 2, bind) == VK_SUCCESS;
        }
    }
    else
    {
        ok = importPlaneMemory(frame.luma.dmabufFd, VK_IMAGE_ASPECT_PLANE_0_BIT, &out.memory[0]) &&
             vkBindImageMemory(vk_->device, out.image, out.memory[0], 0) == VK_SUCCESS;
    }
    if (!ok)
    {
        DestroyImage(out);
        return nullptr;
    }

    VkSamplerYcbcrConversionInfo conversionUse{VK_STRUCTURE_TYPE_SAMPLER_YCBCR_CONVERSION_INFO};
    conversionUse.conversion = conversion_;
    VkImageViewCreateInfo viewInfo{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
    viewInfo.pNext = &conversionUse;
    viewInfo.image = out.image;
    viewInfo.viewType = VK_IMAGE_VIEW_TYPE_2D;
    viewInfo.format = kNv12;
    viewInfo.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    if (vkCreateImageView(vk_->device, &viewInfo, nullptr, &out.view) != VK_SUCCESS)
    {
        DestroyImage(out);
        return nullptr;
    }

    VkDescriptorSetAllocateInfo setInfo{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    setInfo.descriptorPool = descriptorPool_;
    setInfo.descriptorSetCount = 1;
    setInfo.pSetLayouts = &setLayout_;
    if (vkAllocateDescriptorSets(vk_->device, &setInfo, &out.descriptor) != VK_SUCCESS)
    {
        DestroyImage(out);
        return nullptr;
    }
    VkDescriptorImageInfo imageDescriptor{};
    imageDescriptor.imageView = out.view;
    imageDescriptor.imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet = out.descriptor;
    write.dstBinding = 0;
    write.descriptorCount = 1;
    write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    write.pImageInfo = &imageDescriptor;
    vkUpdateDescriptorSets(vk_->device, 1, &write, 0, nullptr);
    out.width = frame.allocWidth;
    out.height = frame.allocHeight;
    OXRF_LOGI("imported decoder buffer %u (gen %llu) %ux%u", frame.bufferIndex,
              static_cast<unsigned long long>(frame.generation), frame.allocWidth, frame.allocHeight);
    return &out;
}

void StreamRenderer::DestroyImage(StreamImage& image)
{
    if (image.descriptor)
    {
        vkFreeDescriptorSets(vk_->device, descriptorPool_, 1, &image.descriptor);
    }
    if (image.view)
    {
        vkDestroyImageView(vk_->device, image.view, nullptr);
    }
    if (image.image)
    {
        vkDestroyImage(vk_->device, image.image, nullptr);
    }
    for (VkDeviceMemory& memory : image.memory)
    {
        if (memory)
        {
            vkFreeMemory(vk_->device, memory, nullptr);
            memory = VK_NULL_HANDLE;
        }
    }
    image = StreamImage{};
}

void StreamRenderer::Retire(uint64_t keyMask, uint64_t keyValue)
{
    bool any = false;
    for (const auto& entry : images_)
    {
        any |= (entry.first & keyMask) == keyValue;
    }
    if (!any)
    {
        return;
    }
    vkQueueWaitIdle(vk_->queue);
    for (auto it = images_.begin(); it != images_.end();)
    {
        if ((it->first & keyMask) == keyValue)
        {
            DestroyImage(it->second);
            it = images_.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

void StreamRenderer::Record(VkCommandBuffer cmd, StreamImage* image, const EyeDraw eyes[2])
{
    VkImageMemoryBarrier acquire{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
    if (image)
    {
        // Take the decoder's buffer from the foreign (V4L2) queue family for sampling.
        acquire.srcAccessMask = 0;
        acquire.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        acquire.oldLayout = VK_IMAGE_LAYOUT_GENERAL;
        acquire.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        acquire.srcQueueFamilyIndex = VK_QUEUE_FAMILY_FOREIGN_EXT;
        acquire.dstQueueFamilyIndex = vk_->queueFamily;
        acquire.image = image->image;
        acquire.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0,
                             nullptr, 0, nullptr, 1, &acquire);
    }

    for (int eye = 0; eye < 2; ++eye)
    {
        const EyeTarget& target = eyes_[eye];
        if (eyes[eye].swapchainIndex >= target.framebuffers.size())
        {
            continue;
        }
        VkClearValue clear{};
        clear.color = {{0.0f, 0.0f, 0.0f, 1.0f}};
        VkRenderPassBeginInfo begin{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
        begin.renderPass = renderPass_;
        begin.framebuffer = target.framebuffers[eyes[eye].swapchainIndex];
        begin.renderArea = {{0, 0}, {target.width, target.height}};
        begin.clearValueCount = 1;
        begin.pClearValues = &clear;
        vkCmdBeginRenderPass(cmd, &begin, VK_SUBPASS_CONTENTS_INLINE);
        const IntRect& rect = eyes[eye].viewport;
        if (image && pipeline_ && rect.width > 0 && rect.height > 0)
        {
            VkViewport viewport{static_cast<float>(rect.x), static_cast<float>(rect.y),
                                static_cast<float>(rect.width), static_cast<float>(rect.height), 0.0f, 1.0f};
            VkRect2D scissor{{rect.x, rect.y}, {static_cast<uint32_t>(rect.width), static_cast<uint32_t>(rect.height)}};
            vkCmdSetViewport(cmd, 0, 1, &viewport);
            vkCmdSetScissor(cmd, 0, 1, &scissor);
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline_);
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipelineLayout_, 0, 1,
                                    &image->descriptor, 0, nullptr);
            PushConstants push{};
            push.uvRect[0] = eyes[eye].uv.u0;
            push.uvRect[1] = eyes[eye].uv.v0;
            push.uvRect[2] = eyes[eye].uv.u1;
            push.uvRect[3] = eyes[eye].uv.v1;
            push.params[0] = srgbTarget_ ? 1.0f : 0.0f;
            vkCmdPushConstants(cmd, pipelineLayout_, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0,
                               sizeof(push), &push);
            vkCmdDraw(cmd, 3, 1, 0, 0);
        }
        vkCmdEndRenderPass(cmd);
    }

    if (image)
    {
        // Hand the buffer back to the decoder's queue family.
        VkImageMemoryBarrier release = acquire;
        release.srcAccessMask = VK_ACCESS_SHADER_READ_BIT;
        release.dstAccessMask = 0;
        release.oldLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        release.newLayout = VK_IMAGE_LAYOUT_GENERAL;
        release.srcQueueFamilyIndex = vk_->queueFamily;
        release.dstQueueFamilyIndex = VK_QUEUE_FAMILY_FOREIGN_EXT;
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, 0, 0,
                             nullptr, 0, nullptr, 1, &release);
    }
}

void StreamRenderer::Destroy()
{
    if (!vk_ || !vk_->device)
    {
        return;
    }
    vkDeviceWaitIdle(vk_->device);
    for (auto& entry : images_)
    {
        DestroyImage(entry.second);
    }
    images_.clear();
    for (EyeTarget& target : eyes_)
    {
        for (VkFramebuffer framebuffer : target.framebuffers)
        {
            vkDestroyFramebuffer(vk_->device, framebuffer, nullptr);
        }
        for (VkImageView view : target.views)
        {
            vkDestroyImageView(vk_->device, view, nullptr);
        }
        target = EyeTarget{};
    }
    if (pipeline_) vkDestroyPipeline(vk_->device, pipeline_, nullptr);
    if (pipelineLayout_) vkDestroyPipelineLayout(vk_->device, pipelineLayout_, nullptr);
    if (descriptorPool_) vkDestroyDescriptorPool(vk_->device, descriptorPool_, nullptr);
    if (setLayout_) vkDestroyDescriptorSetLayout(vk_->device, setLayout_, nullptr);
    if (sampler_) vkDestroySampler(vk_->device, sampler_, nullptr);
    if (conversion_) vkDestroySamplerYcbcrConversion(vk_->device, conversion_, nullptr);
    if (renderPass_) vkDestroyRenderPass(vk_->device, renderPass_, nullptr);
    pipeline_ = VK_NULL_HANDLE;
    pipelineLayout_ = VK_NULL_HANDLE;
    descriptorPool_ = VK_NULL_HANDLE;
    setLayout_ = VK_NULL_HANDLE;
    sampler_ = VK_NULL_HANDLE;
    conversion_ = VK_NULL_HANDLE;
    renderPass_ = VK_NULL_HANDLE;
}

} // namespace oxr::frame
