// SPDX-License-Identifier: MPL-2.0

#include "Swapchain.h"
#include "Runtime.h"
#include <spdlog/spdlog.h>

#import <Metal/Metal.h>
#include <atomic>
#include <utility>

#include "OpenXRPlatform.h"

namespace
{

// A staging slot is held from snapshot until the encoder finishes reading it, i.e.
// for the whole encode latency. In-flight frames = ceil(encodeLatency / framePeriod);
// at 120 Hz (8.33 ms) with a ~35-40 ms encode path that is ~5, so the old pool of
// SwapchainImageCount+1 (=4) saturated every frame ("staging pool is full" ->
// stale streamed frames -> jitter). Size for ~8 frames deep (~66 ms @120 Hz,
// ~110 ms @72 Hz) so a snapshot is essentially always available. Each slot is one
// stereo BGRA8 texture (~20 MB at full res); 8 ~= 160 MB of unified memory.
constexpr uint32_t kMetalStagingImageCount = Swapchain::SwapchainImageCount + 5;
static std::atomic<uint64_t> gMetalSnapshotValue{0};

void ReleaseMetalObject(void* object)
{
    if (object != nullptr)
    {
        [(id)object release];
    }
}

std::shared_ptr<void> RetainMetalObject(id object)
{
    if (object == nil)
    {
        return {};
    }
    return std::shared_ptr<void>((void*)[object retain], ReleaseMetalObject);
}

std::shared_ptr<void> AdoptMetalObject(id object)
{
    if (object == nil)
    {
        return {};
    }
    return std::shared_ptr<void>((void*)object, ReleaseMetalObject);
}

std::shared_ptr<void> MakeStagingLease(const std::shared_ptr<SwapchainStagingSlotState>& state)
{
    if (!state)
    {
        return {};
    }

    state->inUse.store(true, std::memory_order_release);
    return std::shared_ptr<void>(state.get(), [state](void*) {
        state->inUse.store(false, std::memory_order_release);
    });
}

FrameImageSource MakeMetalFrameImageSource(id<MTLTexture> texture,
                                           uint32_t arraySize,
                                           uint32_t arrayIndex,
                                           const std::shared_ptr<void>& lifetime,
                                           const std::shared_ptr<void>& waitEvent,
                                           uint64_t waitValue)
{
    FrameImageSource source = {};
    source.api = GraphicsApi::Metal;
    source.lifetime = lifetime;
    source.sync.kind = FrameSyncKind::MetalSharedEvent;
    source.sync.waitObject = waitEvent;
    source.sync.waitValue = waitValue;

    if (texture == nil)
    {
        return {};
    }

    if (arraySize <= 1 || texture.textureType != MTLTextureType2DArray)
    {
        source.image = RetainMetalObject(texture);
        return source;
    }

    if (arrayIndex >= texture.arrayLength)
    {
        spdlog::warn("OXRSys: arrayIndex {} >= arrayLength {}", arrayIndex, (uint32_t)texture.arrayLength);
        return {};
    }

    id<MTLTexture> sliceView = [texture newTextureViewWithPixelFormat:texture.pixelFormat
                                                          textureType:MTLTextureType2D
                                                               levels:NSMakeRange(0, 1)
                                                               slices:NSMakeRange(arrayIndex, 1)];
    source.image = AdoptMetalObject(sliceView);
    return source;
}

bool IsSupportedMetalFormat(int64_t format)
{
    switch (static_cast<MTLPixelFormat>(format))
    {
        case MTLPixelFormatBGRA8Unorm_sRGB:
        case MTLPixelFormatBGRA8Unorm:
        case MTLPixelFormatRGBA8Unorm_sRGB:
        case MTLPixelFormatRGBA8Unorm:
        case MTLPixelFormatDepth32Float:
        case MTLPixelFormatDepth32Float_Stencil8:
            return true;
        default:
            return false;
    }
}

} // namespace

extern "C" void* OxrsysRetainMetalObjectForSwapchain(void* object)
{
    if (object == nullptr)
    {
        return nullptr;
    }
    return (void*)[(id)object retain];
}

extern "C" void* OxrsysCreateMetalTextureSliceForSwapchain(
    void* object, uint32_t arraySize, uint32_t arrayIndex)
{
    id<MTLTexture> texture = (__bridge id<MTLTexture>)object;
    if (texture == nil || arrayIndex >= arraySize)
    {
        return nullptr;
    }
    if (arraySize <= 1 || texture.textureType != MTLTextureType2DArray)
    {
        return (void*)[texture retain];
    }
    if (arrayIndex >= texture.arrayLength)
    {
        return nullptr;
    }
    return (void*)[texture newTextureViewWithPixelFormat:texture.pixelFormat
                                              textureType:MTLTextureType2D
                                                   levels:NSMakeRange(0, 1)
                                                   slices:NSMakeRange(arrayIndex, 1)];
}

namespace
{

MTLPixelFormat MetalPixelFormatForVulkanColorFormat(uint32_t format)
{
    switch (static_cast<VkFormat>(format))
    {
    case VK_FORMAT_R8G8B8A8_UNORM:
        return MTLPixelFormatRGBA8Unorm;
    case VK_FORMAT_R8G8B8A8_SRGB:
        return MTLPixelFormatRGBA8Unorm_sRGB;
    case VK_FORMAT_B8G8R8A8_UNORM:
        return MTLPixelFormatBGRA8Unorm;
    case VK_FORMAT_B8G8R8A8_SRGB:
        return MTLPixelFormatBGRA8Unorm_sRGB;
    default:
        return MTLPixelFormatInvalid;
    }
}

} // namespace

// The MTLTexture of a Vulkan image whose dedicated memory a Vulkan-on-Metal driver
// exported as an MTLHeap (VK_EXT_external_memory_metal, KosmicKrisp). The driver placed
// its own texture for the image at offset 0 of that placement heap; a texture with the
// same descriptor at the same offset sees the same pixels. The descriptor follows the
// driver's mapping of the image's create info. Its texture usage cannot be read back, so
// each usage the driver is known to give such an image is tried, and only one whose
// size is exactly the heap's is accepted. Returns a +1 texture, or null (fail closed).
extern "C" void* OxrsysCreateMetalTextureOnHeapForSwapchain(
    void* heapObject, uint32_t vkFormat, uint32_t width, uint32_t height,
    uint32_t arrayLayers, uint32_t vkImageUsage, uint32_t vkImageCreateFlags)
{
    @autoreleasepool
    {
        id<MTLHeap> heap = (id<MTLHeap>)heapObject;
        const MTLPixelFormat pixelFormat = MetalPixelFormatForVulkanColorFormat(vkFormat);
        if (heap == nil || ![(id)heap conformsToProtocol:@protocol(MTLHeap)] ||
            heap.type != MTLHeapTypePlacement || pixelFormat == MTLPixelFormatInvalid)
        {
            spdlog::error("OXRSys: Vulkan memory export did not give a placement MTLHeap "
                          "for a supported color format");
            return nullptr;
        }

        MTLTextureUsage usage = 0;
        if (vkImageUsage & (VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
                            VK_IMAGE_USAGE_INPUT_ATTACHMENT_BIT | VK_IMAGE_USAGE_STORAGE_BIT))
        {
            usage |= MTLTextureUsageShaderRead;
        }
        if (vkImageUsage & VK_IMAGE_USAGE_STORAGE_BIT)
        {
            usage |= MTLTextureUsageShaderWrite;
        }
        if (vkImageUsage & (VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                            VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT |
                            VK_IMAGE_USAGE_TRANSFER_DST_BIT))
        {
            usage |= MTLTextureUsageRenderTarget;
        }
        if (vkImageCreateFlags & VK_IMAGE_CREATE_MUTABLE_FORMAT_BIT)
        {
            usage |= MTLTextureUsagePixelFormatView;
        }
        // KosmicKrisp releases also give color images shader write (its transfers can run
        // as compute), which changes the texture's layout and size.
        const MTLTextureUsage candidates[] = {usage | MTLTextureUsageShaderWrite, usage};

        MTLTextureDescriptor* descriptor = [[MTLTextureDescriptor new] autorelease];
        descriptor.textureType = arrayLayers > 1 ? MTLTextureType2DArray : MTLTextureType2D;
        descriptor.pixelFormat = pixelFormat;
        descriptor.width = width;
        descriptor.height = height;
        descriptor.depth = 1;
        descriptor.mipmapLevelCount = 1;
        descriptor.sampleCount = 1;
        descriptor.arrayLength = arrayLayers;
        descriptor.allowGPUOptimizedContents = YES;
        descriptor.resourceOptions = heap.resourceOptions;
        for (const MTLTextureUsage candidate : candidates)
        {
            descriptor.usage = candidate;
            const MTLSizeAndAlign needed =
                [heap.device heapTextureSizeAndAlignWithDescriptor:descriptor];
            if (needed.size != heap.size)
            {
                continue;
            }
            id<MTLTexture> texture = [heap newTextureWithDescriptor:descriptor offset:0];
            if (texture != nil)
            {
                spdlog::debug("OXRSys: Vulkan image placed as MTLTexture usage=0x{:x} size={}",
                              static_cast<unsigned long>(candidate),
                              static_cast<unsigned long>(needed.size));
                return (void*)texture;
            }
        }
        spdlog::error("OXRSys: no MTLTexture matches the exported Vulkan image memory "
                      "({}x{} layers={} heap={} bytes)",
                      width, height, arrayLayers, static_cast<unsigned long>(heap.size));
        return nullptr;
    }
}

// ============================================================================
// Metal initialization
// ============================================================================

void Swapchain::InitMetal(void* metalDevice, const XrSwapchainCreateInfo* createInfo)
{
    if (metalDevice == nullptr || createInfo == nullptr)
    {
        initializationResult_ = XR_ERROR_GRAPHICS_DEVICE_INVALID;
        Runtime::Get().RegisterHandle(handle_, this);
        return;
    }

    width_ = createInfo->width;
    height_ = createInfo->height;
    format_ = createInfo->format;
    arraySize_ = createInfo->arraySize > 0 ? createInfo->arraySize : 1;
    imageCount_ = (createInfo->createFlags & XR_SWAPCHAIN_CREATE_STATIC_IMAGE_BIT) != 0 ? 1 : SwapchainImageCount;

    if (!IsSupportedMetalFormat(format_))
    {
        initializationResult_ = XR_ERROR_SWAPCHAIN_FORMAT_UNSUPPORTED;
        Runtime::Get().RegisterHandle(handle_, this);
        spdlog::error("OXRSys: unsupported Metal swapchain format {}", format_);
        return;
    }

    id<MTLDevice> device = (__bridge id<MTLDevice>)metalDevice;

    MTLTextureDescriptor* desc = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:(MTLPixelFormat)format_
                                                                                    width:width_
                                                                                   height:height_
                                                                                mipmapped:NO];
    // PixelFormatView lets external consumers that import these textures reinterpret the
    // format (a D3D11 translation layer resolving a typeless DXGI_FORMAT_*_TYPELESS desc
    // casts to a concrete format). Metal exempts same-family sRGB casts from this flag, so
    // our own use does not need it, but importers validate against it and reject without.
    desc.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead |
                 MTLTextureUsagePixelFormatView;
    desc.storageMode = MTLStorageModePrivate;
    if (arraySize_ > 1)
    {
        desc.textureType = MTLTextureType2DArray;
        desc.arrayLength = arraySize_;
    }

    textures_.resize(imageCount_);
    imageStates_.assign(imageCount_, ImageState::Available);
    bool textureCreationFailed = false;
    for (uint32_t i = 0; i < imageCount_; i++)
    {
        // Shared (IOSurface-backed) so a consumer outside this process's Metal
        // stack can adopt the image from a MTLSharedTextureHandle instead of
        // copying it. Costs nothing here and is what lets a translation layer
        // (e.g. D3D11-over-Metal under Wine) hand the app the runtime's own
        // swapchain image as a native texture. Falls back to a private texture
        // if the descriptor is not shareable.
        id<MTLTexture> tex = [device newSharedTextureWithDescriptor:desc];
        if (tex == nil)
        {
            spdlog::warn("OXRSys: shared swapchain texture unavailable, "
                         "falling back to a non-shareable image");
            tex = [device newTextureWithDescriptor:desc];
        }
        if (tex == nil)
        {
            textureCreationFailed = true;
        }
        textures_[i] = (void*)tex;
    }

    if (textureCreationFailed)
    {
        initializationResult_ = XR_ERROR_RUNTIME_FAILURE;
        Runtime::Get().RegisterHandle(handle_, this);
        spdlog::error("OXRSys: Metal swapchain texture creation failed format={}", format_);
        return;
    }

    InitMetalStaging(metalDevice);

    Runtime::Get().RegisterHandle(handle_, this);
    spdlog::info("OXRSys: Metal swapchain created {}x{} format={} arraySize={} images={}",
                  width_, height_, format_, arraySize_, imageCount_);
}

void Swapchain::InitMetalStaging(void* metalDevice)
{
    if (imageCount_ <= 1 || metalCommandQueue_ == nullptr)
    {
        return;
    }

    id<MTLDevice> device = (__bridge id<MTLDevice>)metalDevice;
    if (device == nil)
    {
        return;
    }

    MTLTextureDescriptor* desc = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:(MTLPixelFormat)format_
                                                                                    width:width_
                                                                                   height:height_
                                                                                mipmapped:NO];
    // PixelFormatView lets external consumers that import these textures reinterpret the
    // format (a D3D11 translation layer resolving a typeless DXGI_FORMAT_*_TYPELESS desc
    // casts to a concrete format). Metal exempts same-family sRGB casts from this flag, so
    // our own use does not need it, but importers validate against it and reject without.
    desc.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead |
                 MTLTextureUsagePixelFormatView;
    desc.storageMode = MTLStorageModePrivate;
    if (arraySize_ > 1)
    {
        desc.textureType = MTLTextureType2DArray;
        desc.arrayLength = arraySize_;
    }

    snapshotEvent_ = (void*)[device newSharedEvent];
    if (snapshotEvent_ == nullptr)
    {
        spdlog::warn("OXRSys: Metal swapchain staging disabled because MTLSharedEvent creation failed");
        return;
    }

    stagingSlots_.resize(kMetalStagingImageCount);
    for (uint32_t i = 0; i < kMetalStagingImageCount; ++i)
    {
        id<MTLTexture> tex = [device newTextureWithDescriptor:desc];
        stagingSlots_[i].texture = (void*)tex;
        stagingSlots_[i].state = std::make_shared<SwapchainStagingSlotState>();
    }

    spdlog::info("OXRSys: Metal swapchain staging enabled slots={}", kMetalStagingImageCount);
}

void Swapchain::DestroyMetalResources()
{
    lastSnapshotLease_.reset();

    for (const auto& slot : stagingSlots_)
    {
        if (slot.texture)
        {
            [(id<MTLTexture>)slot.texture release];
        }
    }
    stagingSlots_.clear();

    if (snapshotEvent_ != nullptr)
    {
        [(id<MTLSharedEvent>)snapshotEvent_ release];
        snapshotEvent_ = nullptr;
    }

    for (auto* tex : textures_)
    {
        if (tex)
        {
            [(id<MTLTexture>)tex release];
        }
    }
    textures_.clear();
}

// ============================================================================
// Metal images
// ============================================================================

XrResult Swapchain::EnumerateMetalImages(uint32_t /*imageCapacityInput*/,
                                         XrSwapchainImageBaseHeader* images) const
{
    auto* metalImages = reinterpret_cast<XrSwapchainImageMetalKHR*>(images);
    for (uint32_t i = 0; i < imageCount_; i++)
    {
        metalImages[i].type = XR_TYPE_SWAPCHAIN_IMAGE_METAL_KHR;
        metalImages[i].next = nullptr;
        metalImages[i].texture = textures_[i];
    }
    return XR_SUCCESS;
}

// ============================================================================
// Release-time snapshot
// ============================================================================

void Swapchain::SnapshotMetalReleasedImage(bool requested)
{
    hasSnapshot_ = false;
    lastSnapshotValue_ = 0;
    lastSnapshotLease_.reset();

    if (!requested)
    {
        return;
    }

    if (imageCount_ > 1 && !stagingSlots_.empty() &&
        snapshotEvent_ != nullptr && metalCommandQueue_ != nullptr)
    {
        uint32_t stagingIndex = static_cast<uint32_t>(stagingSlots_.size());
        for (uint32_t i = 0; i < stagingSlots_.size(); ++i)
        {
            uint32_t candidate = (nextStagingIndex_ + i) % static_cast<uint32_t>(stagingSlots_.size());
            const auto& slot = stagingSlots_[candidate];
            if (slot.state && !slot.state->inUse.load(std::memory_order_acquire))
            {
                stagingIndex = candidate;
                break;
            }
        }

        if (stagingIndex < stagingSlots_.size())
        {
            StagingSlot& stagingSlot = stagingSlots_[stagingIndex];
            std::shared_ptr<void> lease = MakeStagingLease(stagingSlot.state);
            id<MTLCommandQueue> queue = (__bridge id<MTLCommandQueue>)metalCommandQueue_;
            id<MTLTexture> src = (__bridge id<MTLTexture>)textures_[lastReleasedIndex_];
            id<MTLTexture> dst = (__bridge id<MTLTexture>)stagingSlot.texture;
            id<MTLSharedEvent> event = (__bridge id<MTLSharedEvent>)snapshotEvent_;
            id<MTLCommandBuffer> commandBuffer = [queue commandBuffer];
            id<MTLBlitCommandEncoder> blit = commandBuffer != nil ? [commandBuffer blitCommandEncoder] : nil;
            if (lease && commandBuffer != nil && blit != nil && src != nil && dst != nil && event != nil)
            {
                const uint64_t signalValue = gMetalSnapshotValue.fetch_add(1, std::memory_order_relaxed) + 1;
                [blit copyFromTexture:src toTexture:dst];
                [blit endEncoding];
                [commandBuffer encodeSignalEvent:event value:signalValue];
                [commandBuffer commit];

                lastSnapshotIndex_ = stagingIndex;
                lastSnapshotValue_ = signalValue;
                lastSnapshotLease_ = std::move(lease);
                hasSnapshot_ = true;
                nextStagingIndex_ = (stagingIndex + 1) % static_cast<uint32_t>(stagingSlots_.size());
            }
        }
        else
        {
            spdlog::debug("OXRSys: Metal swapchain staging pool is full; streaming snapshot unavailable");
        }
    }
}

void* Swapchain::GetLastReleasedMetalTextureSlice(uint32_t arrayIndex) const
{
    if (textures_.empty())
    {
        return nullptr;
    }

    id<MTLTexture> tex = (id<MTLTexture>)textures_[lastReleasedIndex_];
    if (!tex)
    {
        return nullptr;
    }

    // For non-array textures, return as-is (retain for caller symmetry)
    if (arraySize_ <= 1 || tex.textureType != MTLTextureType2DArray)
    {
        return (void*)[tex retain];
    }

    // Create a 2D texture view into a specific array slice
    if (arrayIndex >= tex.arrayLength)
    {
        spdlog::warn("OXRSys: arrayIndex {} >= arrayLength {}", arrayIndex, (uint32_t)tex.arrayLength);
        return nullptr;
    }

    id<MTLTexture> sliceView = [tex newTextureViewWithPixelFormat:tex.pixelFormat
                                                      textureType:MTLTextureType2D
                                                           levels:NSMakeRange(0, 1)
                                                           slices:NSMakeRange(arrayIndex, 1)];
    return (void*)sliceView; // caller owns this reference
}

FrameImageSource Swapchain::SnapshotMetalFrameImageSource(uint32_t arrayIndex) const
{
    if (!hasReleasedImage_ || textures_.empty())
    {
        return {};
    }

    if (arrayIndex >= arraySize_)
    {
        spdlog::warn("OXRSys: arrayIndex {} >= arraySize {}", arrayIndex, arraySize_);
        return {};
    }

    if (imageCount_ > 1 && !stagingSlots_.empty())
    {
        if (!hasSnapshot_ || lastSnapshotIndex_ >= stagingSlots_.size() ||
            stagingSlots_[lastSnapshotIndex_].texture == nullptr)
        {
            return {};
        }

        std::shared_ptr<void> waitEvent = RetainMetalObject((id)snapshotEvent_);
        id<MTLTexture> texture = (__bridge id<MTLTexture>)stagingSlots_[lastSnapshotIndex_].texture;
        return MakeMetalFrameImageSource(
            texture, arraySize_, arrayIndex, lastSnapshotLease_, waitEvent, lastSnapshotValue_);
    }

    id<MTLTexture> texture = (__bridge id<MTLTexture>)textures_[lastReleasedIndex_];
    return MakeMetalFrameImageSource(texture, arraySize_, arrayIndex, {}, {}, 0);
}

void Swapchain::ReleaseMetalTextureSlice(void* textureSlice)
{
    if (textureSlice)
    {
        [(id<MTLTexture>)textureSlice release];
    }
}
