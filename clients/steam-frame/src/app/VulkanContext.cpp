// SPDX-License-Identifier: MPL-2.0

#include "VulkanContext.h"

#include <algorithm>
#include <cstring>
#include <vector>

#include "core/Log.h"

namespace oxr::frame
{
namespace
{
const char* const kRequiredDeviceExtensions[] = {
    VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME,
    VK_EXT_EXTERNAL_MEMORY_DMA_BUF_EXTENSION_NAME,
    VK_EXT_IMAGE_DRM_FORMAT_MODIFIER_EXTENSION_NAME,
    VK_EXT_QUEUE_FAMILY_FOREIGN_EXTENSION_NAME,
    VK_KHR_IMAGE_FORMAT_LIST_EXTENSION_NAME, // dependency of the DRM modifier extension
};

template <typename T>
T XrProc(XrInstance instance, const char* name)
{
    PFN_xrVoidFunction function = nullptr;
    if (XR_FAILED(xrGetInstanceProcAddr(instance, name, &function)))
    {
        return nullptr;
    }
    return reinterpret_cast<T>(function);
}
} // namespace

const char* VkResultName(VkResult result)
{
    switch (result)
    {
    case VK_SUCCESS: return "VK_SUCCESS";
    case VK_ERROR_OUT_OF_HOST_MEMORY: return "VK_ERROR_OUT_OF_HOST_MEMORY";
    case VK_ERROR_OUT_OF_DEVICE_MEMORY: return "VK_ERROR_OUT_OF_DEVICE_MEMORY";
    case VK_ERROR_INITIALIZATION_FAILED: return "VK_ERROR_INITIALIZATION_FAILED";
    case VK_ERROR_DEVICE_LOST: return "VK_ERROR_DEVICE_LOST";
    case VK_ERROR_EXTENSION_NOT_PRESENT: return "VK_ERROR_EXTENSION_NOT_PRESENT";
    case VK_ERROR_FEATURE_NOT_PRESENT: return "VK_ERROR_FEATURE_NOT_PRESENT";
    case VK_ERROR_FORMAT_NOT_SUPPORTED: return "VK_ERROR_FORMAT_NOT_SUPPORTED";
    case VK_ERROR_INVALID_EXTERNAL_HANDLE: return "VK_ERROR_INVALID_EXTERNAL_HANDLE";
    default: return "VkResult(other)";
    }
}

bool VulkanContext::Create(XrInstance xrInstance, XrSystemId systemId, std::string* error)
{
    auto getRequirements = XrProc<PFN_xrGetVulkanGraphicsRequirements2KHR>(
        xrInstance, "xrGetVulkanGraphicsRequirements2KHR");
    auto createInstance = XrProc<PFN_xrCreateVulkanInstanceKHR>(xrInstance, "xrCreateVulkanInstanceKHR");
    auto getDevice = XrProc<PFN_xrGetVulkanGraphicsDevice2KHR>(xrInstance, "xrGetVulkanGraphicsDevice2KHR");
    auto createDevice = XrProc<PFN_xrCreateVulkanDeviceKHR>(xrInstance, "xrCreateVulkanDeviceKHR");
    if (!getRequirements || !createInstance || !getDevice || !createDevice)
    {
        *error = "XR_KHR_vulkan_enable2 functions are missing";
        return false;
    }

    XrGraphicsRequirementsVulkan2KHR requirements{XR_TYPE_GRAPHICS_REQUIREMENTS_VULKAN2_KHR};
    if (XR_FAILED(getRequirements(xrInstance, systemId, &requirements)))
    {
        *error = "xrGetVulkanGraphicsRequirements2KHR failed";
        return false;
    }
    const uint32_t minMajor = XR_VERSION_MAJOR(requirements.minApiVersionSupported);
    const uint32_t minMinor = XR_VERSION_MINOR(requirements.minApiVersionSupported);
    apiVersion = VK_MAKE_API_VERSION(0, 1, std::max<uint32_t>(1, minMajor == 1 ? minMinor : 1), 0);
    apiVersion = std::max<uint32_t>(apiVersion, VK_API_VERSION_1_1);

    VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
    app.pApplicationName = "OXRSys Steam Frame client";
    app.applicationVersion = 1;
    app.pEngineName = "oxrsys";
    app.apiVersion = apiVersion;
    VkInstanceCreateInfo instanceInfo{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
    instanceInfo.pApplicationInfo = &app;

    XrVulkanInstanceCreateInfoKHR xrInstanceInfo{XR_TYPE_VULKAN_INSTANCE_CREATE_INFO_KHR};
    xrInstanceInfo.systemId = systemId;
    xrInstanceInfo.pfnGetInstanceProcAddr = vkGetInstanceProcAddr;
    xrInstanceInfo.vulkanCreateInfo = &instanceInfo;
    VkResult vkResult = VK_SUCCESS;
    if (XR_FAILED(createInstance(xrInstance, &xrInstanceInfo, &instance, &vkResult)) ||
        vkResult != VK_SUCCESS)
    {
        *error = std::string("Vulkan instance creation failed: ") + VkResultName(vkResult);
        return false;
    }

    XrVulkanGraphicsDeviceGetInfoKHR deviceGetInfo{XR_TYPE_VULKAN_GRAPHICS_DEVICE_GET_INFO_KHR};
    deviceGetInfo.systemId = systemId;
    deviceGetInfo.vulkanInstance = instance;
    if (XR_FAILED(getDevice(xrInstance, &deviceGetInfo, &physicalDevice)) || !physicalDevice)
    {
        *error = "xrGetVulkanGraphicsDevice2KHR failed";
        return false;
    }

    VkPhysicalDeviceProperties properties{};
    vkGetPhysicalDeviceProperties(physicalDevice, &properties);
    OXRF_LOGI("GPU: %s (Vulkan %u.%u.%u)", properties.deviceName,
              VK_API_VERSION_MAJOR(properties.apiVersion), VK_API_VERSION_MINOR(properties.apiVersion),
              VK_API_VERSION_PATCH(properties.apiVersion));

    uint32_t extensionCount = 0;
    vkEnumerateDeviceExtensionProperties(physicalDevice, nullptr, &extensionCount, nullptr);
    std::vector<VkExtensionProperties> available(extensionCount);
    vkEnumerateDeviceExtensionProperties(physicalDevice, nullptr, &extensionCount, available.data());
    std::vector<const char*> extensions;
    for (const char* name : kRequiredDeviceExtensions)
    {
        const bool present = std::any_of(available.begin(), available.end(), [name](const VkExtensionProperties& e) {
            return std::strcmp(e.extensionName, name) == 0;
        });
        if (!present)
        {
            *error = std::string("the GPU lacks ") + name + " (needed for zero-copy decoder import)";
            return false;
        }
        extensions.push_back(name);
    }

    uint32_t familyCount = 0;
    vkGetPhysicalDeviceQueueFamilyProperties(physicalDevice, &familyCount, nullptr);
    std::vector<VkQueueFamilyProperties> families(familyCount);
    vkGetPhysicalDeviceQueueFamilyProperties(physicalDevice, &familyCount, families.data());
    bool foundFamily = false;
    for (uint32_t i = 0; i < familyCount; ++i)
    {
        if (families[i].queueFlags & VK_QUEUE_GRAPHICS_BIT)
        {
            queueFamily = i;
            foundFamily = true;
            break;
        }
    }
    if (!foundFamily)
    {
        *error = "no graphics queue family";
        return false;
    }

    VkPhysicalDeviceSamplerYcbcrConversionFeatures ycbcrFeatures{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SAMPLER_YCBCR_CONVERSION_FEATURES};
    VkPhysicalDeviceFeatures2 features2{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2};
    features2.pNext = &ycbcrFeatures;
    vkGetPhysicalDeviceFeatures2(physicalDevice, &features2);
    if (!ycbcrFeatures.samplerYcbcrConversion)
    {
        *error = "the GPU does not support samplerYcbcrConversion";
        return false;
    }
    samplerYcbcr = true;

    const float priority = 1.0f;
    VkDeviceQueueCreateInfo queueInfo{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
    queueInfo.queueFamilyIndex = queueFamily;
    queueInfo.queueCount = 1;
    queueInfo.pQueuePriorities = &priority;

    VkPhysicalDeviceSamplerYcbcrConversionFeatures enableYcbcr{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SAMPLER_YCBCR_CONVERSION_FEATURES};
    enableYcbcr.samplerYcbcrConversion = VK_TRUE;
    VkDeviceCreateInfo deviceInfo{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
    deviceInfo.pNext = &enableYcbcr;
    deviceInfo.queueCreateInfoCount = 1;
    deviceInfo.pQueueCreateInfos = &queueInfo;
    deviceInfo.enabledExtensionCount = static_cast<uint32_t>(extensions.size());
    deviceInfo.ppEnabledExtensionNames = extensions.data();

    XrVulkanDeviceCreateInfoKHR xrDeviceInfo{XR_TYPE_VULKAN_DEVICE_CREATE_INFO_KHR};
    xrDeviceInfo.systemId = systemId;
    xrDeviceInfo.pfnGetInstanceProcAddr = vkGetInstanceProcAddr;
    xrDeviceInfo.vulkanPhysicalDevice = physicalDevice;
    xrDeviceInfo.vulkanCreateInfo = &deviceInfo;
    if (XR_FAILED(createDevice(xrInstance, &xrDeviceInfo, &device, &vkResult)) || vkResult != VK_SUCCESS)
    {
        *error = std::string("Vulkan device creation failed: ") + VkResultName(vkResult);
        return false;
    }
    vkGetDeviceQueue(device, queueFamily, 0, &queue);

    getMemoryFdProperties = reinterpret_cast<PFN_vkGetMemoryFdPropertiesKHR>(
        vkGetDeviceProcAddr(device, "vkGetMemoryFdPropertiesKHR"));
    if (!getMemoryFdProperties)
    {
        *error = "vkGetMemoryFdPropertiesKHR missing";
        return false;
    }

    VkCommandPoolCreateInfo poolInfo{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    poolInfo.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    poolInfo.queueFamilyIndex = queueFamily;
    if (vkCreateCommandPool(device, &poolInfo, nullptr, &commandPool) != VK_SUCCESS)
    {
        *error = "vkCreateCommandPool failed";
        return false;
    }
    return true;
}

void VulkanContext::Destroy()
{
    if (device)
    {
        vkDeviceWaitIdle(device);
        if (commandPool)
        {
            vkDestroyCommandPool(device, commandPool, nullptr);
        }
        vkDestroyDevice(device, nullptr);
    }
    if (instance)
    {
        vkDestroyInstance(instance, nullptr);
    }
    *this = VulkanContext{};
}

uint32_t VulkanContext::FindMemoryType(uint32_t typeBits, VkMemoryPropertyFlags required) const
{
    VkPhysicalDeviceMemoryProperties memory{};
    vkGetPhysicalDeviceMemoryProperties(physicalDevice, &memory);
    for (uint32_t i = 0; i < memory.memoryTypeCount; ++i)
    {
        if ((typeBits & (1u << i)) && (memory.memoryTypes[i].propertyFlags & required) == required)
        {
            return i;
        }
    }
    return UINT32_MAX;
}

} // namespace oxr::frame
