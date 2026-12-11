// SPDX-License-Identifier: MPL-2.0

#include "XrApp.h"

#include <oxrsys/protocol/Protocol.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <thread>

#include "core/Log.h"

namespace oxr::frame
{
namespace
{
int64_t NowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

std::string XrResultString(XrInstance instance, XrResult result)
{
    char text[XR_MAX_RESULT_STRING_SIZE] = {};
    if (instance && XR_SUCCEEDED(xrResultToString(instance, result, text)))
    {
        return text;
    }
    return "XrResult(" + std::to_string(static_cast<int>(result)) + ")";
}

#define XR_CHECK_OR(call)                                                                         \
    do                                                                                            \
    {                                                                                             \
        const XrResult xrCheckResult = (call);                                                    \
        if (XR_FAILED(xrCheckResult))                                                             \
        {                                                                                         \
            *error = std::string(#call) + " failed: " + XrResultString(instance_, xrCheckResult); \
            return false;                                                                         \
        }                                                                                         \
    } while (0)

Pose ToPose(const XrPosef& pose)
{
    Pose out;
    out.orientation = Quat{pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w};
    out.position = Vec3{pose.position.x, pose.position.y, pose.position.z};
    return out;
}

XrPosef ToXrPose(const Pose& pose)
{
    XrPosef out{};
    out.orientation = {pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w};
    out.position = {pose.position.x, pose.position.y, pose.position.z};
    return out;
}

bool PoseValid(XrSpaceLocationFlags flags)
{
    return (flags & XR_SPACE_LOCATION_ORIENTATION_VALID_BIT) && (flags & XR_SPACE_LOCATION_POSITION_VALID_BIT);
}
} // namespace

XrApp::XrApp(AppOptions options) : options_(std::move(options)) {}

XrApp::~XrApp() { Shutdown(); }

bool XrApp::InitXr(std::string* error)
{
    uint32_t extensionCount = 0;
    xrEnumerateInstanceExtensionProperties(nullptr, 0, &extensionCount, nullptr);
    std::vector<XrExtensionProperties> extensions(extensionCount, {XR_TYPE_EXTENSION_PROPERTIES});
    xrEnumerateInstanceExtensionProperties(nullptr, extensionCount, &extensionCount, extensions.data());
    const bool haveVulkan2 = std::any_of(extensions.begin(), extensions.end(), [](const XrExtensionProperties& e) {
        return std::strcmp(e.extensionName, XR_KHR_VULKAN_ENABLE2_EXTENSION_NAME) == 0;
    });
    if (!haveVulkan2)
    {
        *error = "the OpenXR runtime does not offer XR_KHR_vulkan_enable2 (launch this from Steam so "
                 "SteamVR's runtime is used)";
        return false;
    }

    const char* enabled[] = {XR_KHR_VULKAN_ENABLE2_EXTENSION_NAME};
    XrInstanceCreateInfo createInfo{XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(createInfo.applicationInfo.applicationName, "OXRSys", XR_MAX_APPLICATION_NAME_SIZE - 1);
    createInfo.applicationInfo.applicationVersion = 1;
    std::strncpy(createInfo.applicationInfo.engineName, "oxrsys-frame", XR_MAX_ENGINE_NAME_SIZE - 1);
    createInfo.applicationInfo.apiVersion = XR_API_VERSION_1_0; // the Frame rejects 1.1
    createInfo.enabledExtensionCount = 1;
    createInfo.enabledExtensionNames = enabled;
    XR_CHECK_OR(xrCreateInstance(&createInfo, &instance_));

    XrInstanceProperties instanceProperties{XR_TYPE_INSTANCE_PROPERTIES};
    xrGetInstanceProperties(instance_, &instanceProperties);
    OXRF_LOGI("OpenXR runtime: %s %u.%u.%u", instanceProperties.runtimeName,
              XR_VERSION_MAJOR(instanceProperties.runtimeVersion),
              XR_VERSION_MINOR(instanceProperties.runtimeVersion),
              XR_VERSION_PATCH(instanceProperties.runtimeVersion));

    XrSystemGetInfo systemInfo{XR_TYPE_SYSTEM_GET_INFO};
    systemInfo.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
    XR_CHECK_OR(xrGetSystem(instance_, &systemInfo, &systemId_));
    XrSystemProperties systemProperties{XR_TYPE_SYSTEM_PROPERTIES};
    xrGetSystemProperties(instance_, systemId_, &systemProperties);
    if (systemProperties.systemName[0])
    {
        systemName_ = systemProperties.systemName;
    }
    OXRF_LOGI("headset: %s", systemName_.c_str());

    uint32_t viewCount = 0;
    XR_CHECK_OR(xrEnumerateViewConfigurationViews(instance_, systemId_, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO,
                                                  0, &viewCount, nullptr));
    if (viewCount != 2)
    {
        *error = "expected a stereo view configuration";
        return false;
    }
    viewConfigs_.assign(viewCount, {XR_TYPE_VIEW_CONFIGURATION_VIEW});
    XR_CHECK_OR(xrEnumerateViewConfigurationViews(instance_, systemId_, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO,
                                                  viewCount, &viewCount, viewConfigs_.data()));

    if (!vk_.Create(instance_, systemId_, error))
    {
        return false;
    }

    XrGraphicsBindingVulkan2KHR binding{XR_TYPE_GRAPHICS_BINDING_VULKAN2_KHR};
    binding.instance = vk_.instance;
    binding.physicalDevice = vk_.physicalDevice;
    binding.device = vk_.device;
    binding.queueFamilyIndex = vk_.queueFamily;
    binding.queueIndex = 0;
    XrSessionCreateInfo sessionInfo{XR_TYPE_SESSION_CREATE_INFO};
    sessionInfo.next = &binding;
    sessionInfo.systemId = systemId_;
    XR_CHECK_OR(xrCreateSession(instance_, &sessionInfo, &session_));

    uint32_t spaceCount = 0;
    xrEnumerateReferenceSpaces(session_, 0, &spaceCount, nullptr);
    std::vector<XrReferenceSpaceType> spaces(spaceCount);
    xrEnumerateReferenceSpaces(session_, spaceCount, &spaceCount, spaces.data());
    const bool haveStage = std::find(spaces.begin(), spaces.end(), XR_REFERENCE_SPACE_TYPE_STAGE) != spaces.end();
    XrReferenceSpaceCreateInfo spaceInfo{XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
    spaceInfo.referenceSpaceType = haveStage ? XR_REFERENCE_SPACE_TYPE_STAGE : XR_REFERENCE_SPACE_TYPE_LOCAL;
    spaceInfo.poseInReferenceSpace.orientation.w = 1.0f;
    XR_CHECK_OR(xrCreateReferenceSpace(session_, &spaceInfo, &appSpace_));
    spaceInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_VIEW;
    XR_CHECK_OR(xrCreateReferenceSpace(session_, &spaceInfo, &viewSpace_));
    OXRF_LOGI("tracking space: %s", haveStage ? "STAGE" : "LOCAL");

    if (!CreateActions(error) || !CreateSwapchains(error))
    {
        return false;
    }

    for (FrameSlot& slot : slots_)
    {
        VkCommandBufferAllocateInfo allocateInfo{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
        allocateInfo.commandPool = vk_.commandPool;
        allocateInfo.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        allocateInfo.commandBufferCount = 1;
        VkFenceCreateInfo fenceInfo{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
        if (vkAllocateCommandBuffers(vk_.device, &allocateInfo, &slot.cmd) != VK_SUCCESS ||
            vkCreateFence(vk_.device, &fenceInfo, nullptr, &slot.fence) != VK_SUCCESS)
        {
            *error = "cannot create command buffers";
            return false;
        }
    }
    return true;
}

bool XrApp::CreateActions(std::string* error)
{
    XrActionSetCreateInfo setInfo{XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strcpy(setInfo.actionSetName, "oxrsys");
    std::strcpy(setInfo.localizedActionSetName, "OXRSys");
    XR_CHECK_OR(xrCreateActionSet(instance_, &setInfo, &actionSet_));
    xrStringToPath(instance_, "/user/hand/left", &handPaths_[0]);
    xrStringToPath(instance_, "/user/hand/right", &handPaths_[1]);

    auto makeAction = [&](XrAction* action, const char* name, XrActionType type) -> bool {
        XrActionCreateInfo info{XR_TYPE_ACTION_CREATE_INFO};
        info.actionType = type;
        std::strncpy(info.actionName, name, XR_MAX_ACTION_NAME_SIZE - 1);
        std::strncpy(info.localizedActionName, name, XR_MAX_LOCALIZED_ACTION_NAME_SIZE - 1);
        info.countSubactionPaths = 2;
        info.subactionPaths = handPaths_;
        return XR_SUCCEEDED(xrCreateAction(actionSet_, &info, action));
    };
    if (!makeAction(&gripPose_, "grip_pose", XR_ACTION_TYPE_POSE_INPUT) ||
        !makeAction(&aimPose_, "aim_pose", XR_ACTION_TYPE_POSE_INPUT) ||
        !makeAction(&trigger_, "trigger", XR_ACTION_TYPE_FLOAT_INPUT) ||
        !makeAction(&squeeze_, "squeeze", XR_ACTION_TYPE_FLOAT_INPUT) ||
        !makeAction(&thumbstick_, "thumbstick", XR_ACTION_TYPE_VECTOR2F_INPUT) ||
        !makeAction(&primary_, "primary_button", XR_ACTION_TYPE_BOOLEAN_INPUT) ||
        !makeAction(&secondary_, "secondary_button", XR_ACTION_TYPE_BOOLEAN_INPUT) ||
        !makeAction(&menu_, "menu", XR_ACTION_TYPE_BOOLEAN_INPUT) ||
        !makeAction(&thumbstickClick_, "thumbstick_click", XR_ACTION_TYPE_BOOLEAN_INPUT))
    {
        *error = "xrCreateAction failed";
        return false;
    }

    struct Binding
    {
        XrAction action;
        const char* path;
    };
    auto suggest = [&](const char* profile, const std::vector<Binding>& bindings) {
        XrPath profilePath = XR_NULL_PATH;
        xrStringToPath(instance_, profile, &profilePath);
        std::vector<XrActionSuggestedBinding> suggested;
        for (const Binding& binding : bindings)
        {
            XrPath path = XR_NULL_PATH;
            if (XR_SUCCEEDED(xrStringToPath(instance_, binding.path, &path)))
            {
                suggested.push_back({binding.action, path});
            }
        }
        XrInteractionProfileSuggestedBinding info{XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
        info.interactionProfile = profilePath;
        info.countSuggestedBindings = static_cast<uint32_t>(suggested.size());
        info.suggestedBindings = suggested.data();
        const XrResult result = xrSuggestInteractionProfileBindings(instance_, &info);
        if (XR_FAILED(result))
        {
            OXRF_LOGW("bindings for %s rejected: %s", profile, XrResultString(instance_, result).c_str());
        }
    };
    // The Frame's runtime emulates Touch controllers for apps; Index and simple controllers cover
    // other SteamVR setups.
    suggest("/interaction_profiles/oculus/touch_controller",
            {{gripPose_, "/user/hand/left/input/grip/pose"},
             {gripPose_, "/user/hand/right/input/grip/pose"},
             {aimPose_, "/user/hand/left/input/aim/pose"},
             {aimPose_, "/user/hand/right/input/aim/pose"},
             {trigger_, "/user/hand/left/input/trigger/value"},
             {trigger_, "/user/hand/right/input/trigger/value"},
             {squeeze_, "/user/hand/left/input/squeeze/value"},
             {squeeze_, "/user/hand/right/input/squeeze/value"},
             {thumbstick_, "/user/hand/left/input/thumbstick"},
             {thumbstick_, "/user/hand/right/input/thumbstick"},
             {thumbstickClick_, "/user/hand/left/input/thumbstick/click"},
             {thumbstickClick_, "/user/hand/right/input/thumbstick/click"},
             {primary_, "/user/hand/left/input/x/click"},
             {primary_, "/user/hand/right/input/a/click"},
             {secondary_, "/user/hand/left/input/y/click"},
             {secondary_, "/user/hand/right/input/b/click"},
             {menu_, "/user/hand/left/input/menu/click"}});
    suggest("/interaction_profiles/valve/index_controller",
            {{gripPose_, "/user/hand/left/input/grip/pose"},
             {gripPose_, "/user/hand/right/input/grip/pose"},
             {aimPose_, "/user/hand/left/input/aim/pose"},
             {aimPose_, "/user/hand/right/input/aim/pose"},
             {trigger_, "/user/hand/left/input/trigger/value"},
             {trigger_, "/user/hand/right/input/trigger/value"},
             {squeeze_, "/user/hand/left/input/squeeze/value"},
             {squeeze_, "/user/hand/right/input/squeeze/value"},
             {thumbstick_, "/user/hand/left/input/thumbstick"},
             {thumbstick_, "/user/hand/right/input/thumbstick"},
             {thumbstickClick_, "/user/hand/left/input/thumbstick/click"},
             {thumbstickClick_, "/user/hand/right/input/thumbstick/click"},
             {primary_, "/user/hand/left/input/a/click"},
             {primary_, "/user/hand/right/input/a/click"},
             {secondary_, "/user/hand/left/input/b/click"},
             {secondary_, "/user/hand/right/input/b/click"}});
    suggest("/interaction_profiles/khr/simple_controller",
            {{gripPose_, "/user/hand/left/input/grip/pose"},
             {gripPose_, "/user/hand/right/input/grip/pose"},
             {aimPose_, "/user/hand/left/input/aim/pose"},
             {aimPose_, "/user/hand/right/input/aim/pose"},
             {trigger_, "/user/hand/left/input/select/click"},
             {trigger_, "/user/hand/right/input/select/click"},
             {menu_, "/user/hand/left/input/menu/click"}});

    for (int hand = 0; hand < 2; ++hand)
    {
        XrActionSpaceCreateInfo spaceInfo{XR_TYPE_ACTION_SPACE_CREATE_INFO};
        spaceInfo.subactionPath = handPaths_[hand];
        spaceInfo.poseInActionSpace.orientation.w = 1.0f;
        spaceInfo.action = gripPose_;
        XR_CHECK_OR(xrCreateActionSpace(session_, &spaceInfo, &gripSpaces_[hand]));
        spaceInfo.action = aimPose_;
        XR_CHECK_OR(xrCreateActionSpace(session_, &spaceInfo, &aimSpaces_[hand]));
    }
    XrSessionActionSetsAttachInfo attach{XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    attach.countActionSets = 1;
    attach.actionSets = &actionSet_;
    XR_CHECK_OR(xrAttachSessionActionSets(session_, &attach));
    return true;
}

bool XrApp::CreateSwapchains(std::string* error)
{
    uint32_t formatCount = 0;
    XR_CHECK_OR(xrEnumerateSwapchainFormats(session_, 0, &formatCount, nullptr));
    std::vector<int64_t> formats(formatCount);
    XR_CHECK_OR(xrEnumerateSwapchainFormats(session_, formatCount, &formatCount, formats.data()));
    for (VkFormat preferred : {VK_FORMAT_R8G8B8A8_SRGB, VK_FORMAT_B8G8R8A8_SRGB, VK_FORMAT_R8G8B8A8_UNORM,
                               VK_FORMAT_B8G8R8A8_UNORM})
    {
        if (std::find(formats.begin(), formats.end(), static_cast<int64_t>(preferred)) != formats.end())
        {
            swapchainFormat_ = preferred;
            break;
        }
    }
    if (swapchainFormat_ == VK_FORMAT_UNDEFINED)
    {
        *error = "no 8-bit RGBA swapchain format";
        return false;
    }
    if (!renderer_.Init(&vk_, swapchainFormat_, error))
    {
        return false;
    }

    for (int eye = 0; eye < 2; ++eye)
    {
        EyeSwapchain& swapchain = swapchains_[eye];
        swapchain.width = viewConfigs_[eye].recommendedImageRectWidth;
        swapchain.height = viewConfigs_[eye].recommendedImageRectHeight;
        XrSwapchainCreateInfo info{XR_TYPE_SWAPCHAIN_CREATE_INFO};
        info.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT;
        info.format = swapchainFormat_;
        info.sampleCount = 1;
        info.width = swapchain.width;
        info.height = swapchain.height;
        info.faceCount = 1;
        info.arraySize = 1;
        info.mipCount = 1;
        XR_CHECK_OR(xrCreateSwapchain(session_, &info, &swapchain.handle));
        uint32_t imageCount = 0;
        XR_CHECK_OR(xrEnumerateSwapchainImages(swapchain.handle, 0, &imageCount, nullptr));
        std::vector<XrSwapchainImageVulkan2KHR> images(imageCount, {XR_TYPE_SWAPCHAIN_IMAGE_VULKAN2_KHR});
        XR_CHECK_OR(xrEnumerateSwapchainImages(swapchain.handle, imageCount, &imageCount,
                                               reinterpret_cast<XrSwapchainImageBaseHeader*>(images.data())));
        for (const auto& image : images)
        {
            swapchain.images.push_back(image.image);
        }
        if (!renderer_.SetEyeTargets(eye, swapchain.images, swapchain.width, swapchain.height))
        {
            *error = "cannot create framebuffers";
            return false;
        }
    }
    hud_.Init(session_, &vk_, swapchainFormat_); // optional: the panel is skipped if this fails
    OXRF_LOGI("eye swapchains %ux%u (format %d)", swapchains_[0].width, swapchains_[0].height,
              static_cast<int>(swapchainFormat_));
    return true;
}

void XrApp::StartNetworking(uint32_t refreshRateHz)
{
    SessionConfig config;
    config.hosts = options_.hosts;
    config.listenForBroadcasts = options_.listenForBroadcasts;
    config.autoDiscover = options_.listenForBroadcasts;
    config.connect.deviceName = systemName_;
    config.connect.refreshRateHz = refreshRateHz;
    config.connect.audioOutput = options_.audio;

    SessionCallbacks callbacks;
    callbacks.onConnected = [this](const ParsedAnnounce& announce, const std::string& host) {
        accessUnits_.Clear();
        poses_.Clear();
        {
            std::lock_guard<std::mutex> lock(announceMutex_);
            announce_ = announce;
        }
        connected_ = true;
        hudShowUntilNs_ = NowNs() + 6'000'000'000; // show the panel briefly after connecting
        OXRF_LOGI("streaming from %s", host.c_str());
    };
    callbacks.onDisconnected = [this](const std::string&) {
        connected_ = false;
        accessUnits_.Clear();
    };
    callbacks.onAccessUnit = [this](AccessUnit&& unit) {
        if (!accessUnits_.Push(std::move(unit)) && network_)
        {
            network_->RequestKeyframe(protocol::KEYFRAME_REASON_FRAME_LOSS, 0);
        }
    };
    callbacks.onRenderPose = [this](const ReceivedRenderPose& pose) { poses_.Store(pose); };
    if (options_.audio)
    {
        audio_ = std::make_unique<AudioOutput>();
        callbacks.onAudio = [this](const protocol::AudioPacketHeader& header, const float* samples,
                                   size_t frames) {
            audio_->Write(samples, frames, header.sampleRateHz, header.channels);
        };
    }

    network_ = std::make_unique<Session>(config, callbacks);
    std::string error;
    if (!network_->Start(&error))
    {
        OXRF_LOGE("network: %s (retrying in 5 s)", error.c_str());
        network_.reset();
        networkRetryAfterNs_ = NowNs() + 5'000'000'000;
        return;
    }
    DecodeThread::Callbacks decodeCallbacks;
    decodeCallbacks.requestKeyframe = [this](uint32_t reasons, uint32_t detail) {
        if (network_)
        {
            network_->RequestKeyframe(reasons, detail);
        }
    };
    decode_ = std::make_unique<DecodeThread>(accessUnits_, mailbox_, decodeCallbacks);
    decode_->Start();
    networkRunning_ = true;
    networkThread_ = std::thread([this] {
        while (networkRunning_)
        {
            network_->Poll(5);
        }
    });
}

void XrApp::StopNetworking()
{
    networkRunning_ = false;
    if (networkThread_.joinable())
    {
        networkThread_.join();
    }
    if (network_)
    {
        network_->Stop(); // tells the host we are leaving
    }
    accessUnits_.Close();
    if (decode_)
    {
        decode_->Stop();
    }
    if (audio_)
    {
        audio_->Stop();
    }
}

void XrApp::PollEvents()
{
    XrEventDataBuffer event{XR_TYPE_EVENT_DATA_BUFFER};
    while (xrPollEvent(instance_, &event) == XR_SUCCESS)
    {
        switch (event.type)
        {
        case XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED:
        {
            const auto& changed = *reinterpret_cast<XrEventDataSessionStateChanged*>(&event);
            sessionState_ = changed.state;
            OXRF_LOGI("session state %d", static_cast<int>(sessionState_));
            if (sessionState_ == XR_SESSION_STATE_READY)
            {
                XrSessionBeginInfo begin{XR_TYPE_SESSION_BEGIN_INFO};
                begin.primaryViewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
                if (XR_SUCCEEDED(xrBeginSession(session_, &begin)))
                {
                    sessionRunning_ = true;
                }
            }
            else if (sessionState_ == XR_SESSION_STATE_STOPPING)
            {
                xrEndSession(session_);
                sessionRunning_ = false;
            }
            else if (sessionState_ == XR_SESSION_STATE_EXITING || sessionState_ == XR_SESSION_STATE_LOSS_PENDING)
            {
                quit_ = true;
            }
            break;
        }
        case XR_TYPE_EVENT_DATA_INSTANCE_LOSS_PENDING:
            quit_ = true;
            break;
        case XR_TYPE_EVENT_DATA_REFERENCE_SPACE_CHANGE_PENDING:
            OXRF_LOGI("reference space change pending (recenter)");
            break;
        default:
            break;
        }
        event = XrEventDataBuffer{XR_TYPE_EVENT_DATA_BUFFER};
    }
}

void XrApp::SendTracking(XrTime time, const std::vector<XrView>& views, bool viewsValid)
{
    if (!network_)
    {
        return;
    }
    TrackingSample sample;
    sample.timeNs = time;
    sample.headValid = viewsValid;
    sample.leftEye = ToPose(views[0].pose);
    sample.rightEye = ToPose(views[1].pose);
    sample.leftEyeFov = Fov{views[0].fov.angleLeft, views[0].fov.angleRight, views[0].fov.angleUp,
                            views[0].fov.angleDown};

    XrSpaceVelocity velocity{XR_TYPE_SPACE_VELOCITY};
    XrSpaceLocation head{XR_TYPE_SPACE_LOCATION};
    head.next = &velocity;
    if (XR_SUCCEEDED(xrLocateSpace(viewSpace_, appSpace_, time, &head)))
    {
        sample.velocityValid = (velocity.velocityFlags & XR_SPACE_VELOCITY_LINEAR_VALID_BIT) &&
                               (velocity.velocityFlags & XR_SPACE_VELOCITY_ANGULAR_VALID_BIT);
        sample.headLinearVelocity = Vec3{velocity.linearVelocity.x, velocity.linearVelocity.y, velocity.linearVelocity.z};
        sample.headAngularVelocity =
            Vec3{velocity.angularVelocity.x, velocity.angularVelocity.y, velocity.angularVelocity.z};
    }

    for (int hand = 0; hand < 2; ++hand)
    {
        ControllerSample& controller = sample.controllers[hand];
        XrActionStateGetInfo get{XR_TYPE_ACTION_STATE_GET_INFO};
        get.subactionPath = handPaths_[hand];

        get.action = gripPose_;
        XrActionStatePose poseState{XR_TYPE_ACTION_STATE_POSE};
        xrGetActionStatePose(session_, &get, &poseState);
        XrSpaceLocation grip{XR_TYPE_SPACE_LOCATION};
        if (poseState.isActive && XR_SUCCEEDED(xrLocateSpace(gripSpaces_[hand], appSpace_, time, &grip)) &&
            PoseValid(grip.locationFlags))
        {
            controller.active = true;
            controller.grip = ToPose(grip.pose);
        }
        XrSpaceLocation aim{XR_TYPE_SPACE_LOCATION};
        if (controller.active && XR_SUCCEEDED(xrLocateSpace(aimSpaces_[hand], appSpace_, time, &aim)) &&
            PoseValid(aim.locationFlags))
        {
            controller.aimValid = true;
            controller.aim = ToPose(aim.pose);
        }

        XrActionStateFloat floatState{XR_TYPE_ACTION_STATE_FLOAT};
        get.action = trigger_;
        if (XR_SUCCEEDED(xrGetActionStateFloat(session_, &get, &floatState)) && floatState.isActive)
        {
            controller.trigger = floatState.currentState;
        }
        floatState = XrActionStateFloat{XR_TYPE_ACTION_STATE_FLOAT};
        get.action = squeeze_;
        if (XR_SUCCEEDED(xrGetActionStateFloat(session_, &get, &floatState)) && floatState.isActive)
        {
            controller.squeeze = floatState.currentState;
        }
        XrActionStateVector2f stick{XR_TYPE_ACTION_STATE_VECTOR2F};
        get.action = thumbstick_;
        if (XR_SUCCEEDED(xrGetActionStateVector2f(session_, &get, &stick)) && stick.isActive)
        {
            controller.thumbstick[0] = stick.currentState.x;
            controller.thumbstick[1] = stick.currentState.y;
        }
        auto button = [&](XrAction action) {
            XrActionStateBoolean state{XR_TYPE_ACTION_STATE_BOOLEAN};
            get.action = action;
            return XR_SUCCEEDED(xrGetActionStateBoolean(session_, &get, &state)) && state.isActive &&
                   state.currentState;
        };
        controller.primaryButton = button(primary_);
        controller.secondaryButton = button(secondary_);
        controller.menuButton = button(menu_);
        controller.thumbstickClick = button(thumbstickClick_);
        if (hand == 0)
        {
            leftStickDown_ = controller.thumbstickClick;
        }
    }
    network_->SendTracking(trackingBuilder_.Build(sample));
}

void XrApp::UpdateCurrentFrame(int64_t nowNs)
{
    if (auto newest = mailbox_.TakeNewest())
    {
        if (current_)
        {
            previousShownUs_ = current_->presentationTimeUs;
            mailbox_.Retire(*current_, currentLastUse_);
        }
        current_ = std::move(newest);
        ++newFramesInWindow_;
        if (current_->receiveTimeNs > 0)
        {
            frameAgeMs_ = static_cast<double>(nowNs - current_->receiveTimeNs) / 1e6;
        }
        currentLastUse_ = 0;
        currentTakenNs_ = nowNs;
        const auto resolved = poses_.Resolve(current_->presentationTimeUs, displayPeriodNs_, previousShownUs_, true);
        currentHasPose_ = resolved.found;
        currentPose_ = resolved.pose;
    }
    else if (current_ && (nowNs - currentTakenNs_ > options_.staleFrameTimeoutNs || !connected_))
    {
        // Stream stalled or ended: black rather than a frozen picture.
        mailbox_.Retire(*current_, currentLastUse_);
        current_.reset();
    }
}

void XrApp::RunFrame()
{
    XrFrameWaitInfo waitInfo{XR_TYPE_FRAME_WAIT_INFO};
    XrFrameState frameState{XR_TYPE_FRAME_STATE};
    if (XR_FAILED(xrWaitFrame(session_, &waitInfo, &frameState)))
    {
        return;
    }
    XrFrameBeginInfo beginInfo{XR_TYPE_FRAME_BEGIN_INFO};
    if (XR_FAILED(xrBeginFrame(session_, &beginInfo)))
    {
        return;
    }
    if (frameState.predictedDisplayPeriod > 0)
    {
        displayPeriodNs_ = frameState.predictedDisplayPeriod;
        // Skip the compositor's warm-up frames, then measure over a longer window.
        ++framesWaited_;
        if (framesWaited_ > 90 && periodSamplesNs_.size() < 90)
        {
            periodSamplesNs_.push_back(frameState.predictedDisplayPeriod);
        }
    }
    if (!network_ && periodSamplesNs_.size() >= 90 && NowNs() >= networkRetryAfterNs_)
    {
        uint32_t hz = RefreshRateFromPeriods(periodSamplesNs_);
        if (hz == 0)
        {
            hz = 90;
        }
        OXRF_LOGI("display refresh %u Hz", hz);
        announcedRefreshHz_ = hz;
        StartNetworking(hz);
    }

    // GPU work that finished since the last frame: its frames can go back to the decoder, even
    // while nothing is being rendered (otherwise the decoder would run out of buffers).
    for (FrameSlot& slot : slots_)
    {
        if (slot.submitted && vkGetFenceStatus(vk_.device, slot.fence) == VK_SUCCESS)
        {
            completedGpuValue_ = std::max(completedGpuValue_, slot.value);
            slot.submitted = false;
        }
    }
    mailbox_.GpuProgress(completedGpuValue_);

    // Decoder generations / instances retired since last frame: drop their imported images, and the
    // current frame if it came from a decoder that no longer exists (its fds are closed).
    if (decode_)
    {
        for (const auto& [mask, value] : decode_->TakeRetirements())
        {
            if (current_ && (current_->ImportKey() & mask) == value)
            {
                mailbox_.Retire(*current_, currentLastUse_);
                current_.reset();
            }
            renderer_.Retire(mask, value);
        }
    }

    if (sessionState_ == XR_SESSION_STATE_FOCUSED)
    {
        XrActiveActionSet active{actionSet_, XR_NULL_PATH};
        XrActionsSyncInfo sync{XR_TYPE_ACTIONS_SYNC_INFO};
        sync.countActiveActionSets = 1;
        sync.activeActionSets = &active;
        xrSyncActions(session_, &sync);
    }

    std::vector<XrView> views(2, {XR_TYPE_VIEW});
    XrViewLocateInfo locateInfo{XR_TYPE_VIEW_LOCATE_INFO};
    locateInfo.viewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
    locateInfo.displayTime = frameState.predictedDisplayTime;
    locateInfo.space = appSpace_;
    XrViewState viewState{XR_TYPE_VIEW_STATE};
    uint32_t viewCount = 0;
    const bool located = XR_SUCCEEDED(xrLocateViews(session_, &locateInfo, &viewState, 2, &viewCount, views.data()));
    const bool viewsValid = located && PoseValid(viewState.viewStateFlags);
    if (located)
    {
        SendTracking(frameState.predictedDisplayTime, views, viewsValid);
    }

    const int64_t now = NowNs();
    UpdateCurrentFrame(now);

    std::vector<XrCompositionLayerBaseHeader*> layers;
    XrCompositionLayerProjection projection{XR_TYPE_COMPOSITION_LAYER_PROJECTION};
    XrCompositionLayerProjectionView projectionViews[2]{{XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW},
                                                        {XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW}};
    if (frameState.shouldRender && located)
    {
        FrameSlot& slot = slots_[frameCounter_++ % 2];
        if (slot.submitted)
        {
            vkWaitForFences(vk_.device, 1, &slot.fence, VK_TRUE, UINT64_MAX);
            completedGpuValue_ = std::max(completedGpuValue_, slot.value);
            mailbox_.GpuProgress(completedGpuValue_);
            slot.submitted = false;
        }
        vkResetFences(vk_.device, 1, &slot.fence);

        StreamImage* image = nullptr;
        double eyeAspect = 1.0;
        if (current_)
        {
            image = renderer_.Import(current_->ImportKey(), current_->frame);
            std::lock_guard<std::mutex> lock(announceMutex_);
            eyeAspect = StreamEyeAspect(announce_.announce.renderWidth, announce_.announce.renderHeight,
                                        announce_.encodedWidth, announce_.encodedHeight);
        }

        StreamRenderer::EyeDraw draws[2];
        uint32_t imageIndices[2] = {0, 0};
        bool acquired = true;
        for (int eye = 0; eye < 2; ++eye)
        {
            XrSwapchainImageAcquireInfo acquireInfo{XR_TYPE_SWAPCHAIN_IMAGE_ACQUIRE_INFO};
            XrSwapchainImageWaitInfo imageWait{XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
            imageWait.timeout = XR_INFINITE_DURATION;
            acquired &= XR_SUCCEEDED(xrAcquireSwapchainImage(swapchains_[eye].handle, &acquireInfo, &imageIndices[eye])) &&
                        XR_SUCCEEDED(xrWaitSwapchainImage(swapchains_[eye].handle, &imageWait));
            draws[eye].swapchainIndex = imageIndices[eye];
            draws[eye].viewport = AspectFitRect(static_cast<int32_t>(swapchains_[eye].width),
                                                static_cast<int32_t>(swapchains_[eye].height), eyeAspect);
            if (current_)
            {
                const DecodedFrame& f = current_->frame;
                draws[eye].uv = StereoEyeUv(f.allocWidth, f.allocHeight, f.visibleX, f.visibleY, f.visibleWidth,
                                            f.visibleHeight, eye);
            }
        }

        if (acquired)
        {
            VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
            begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
            vkResetCommandBuffer(slot.cmd, 0);
            vkBeginCommandBuffer(slot.cmd, &begin);
            renderer_.Record(slot.cmd, image, draws);
            vkEndCommandBuffer(slot.cmd);
            VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
            submit.commandBufferCount = 1;
            submit.pCommandBuffers = &slot.cmd;
            if (vkQueueSubmit(vk_.queue, 1, &submit, slot.fence) == VK_SUCCESS)
            {
                slot.submitted = true;
                slot.value = ++gpuValue_;
                if (image)
                {
                    currentLastUse_ = slot.value;
                    ++framesShown_;
                }
            }
        }
        for (int eye = 0; eye < 2; ++eye)
        {
            XrSwapchainImageReleaseInfo releaseInfo{XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO};
            xrReleaseSwapchainImage(swapchains_[eye].handle, &releaseInfo);
        }

        if (acquired && image)
        {
            const float ipd = PlausibleIpd(ToPose(views[0].pose).position, ToPose(views[1].pose).position);
            for (int eye = 0; eye < 2; ++eye)
            {
                XrCompositionLayerProjectionView& view = projectionViews[eye];
                view.fov = views[eye].fov;
                if (currentHasPose_)
                {
                    Pose head;
                    head.orientation = Quat{currentPose_.orientation[0], currentPose_.orientation[1],
                                            currentPose_.orientation[2], currentPose_.orientation[3]};
                    head.position = Vec3{currentPose_.position[0], currentPose_.position[1], currentPose_.position[2]};
                    view.pose = ToXrPose(EyePoseFromHeadPose(head, eye, ipd));
                }
                else
                {
                    view.pose = views[eye].pose;
                }
                view.subImage.swapchain = swapchains_[eye].handle;
                view.subImage.imageRect = {{draws[eye].viewport.x, draws[eye].viewport.y},
                                           {draws[eye].viewport.width, draws[eye].viewport.height}};
                view.subImage.imageArrayIndex = 0;
            }
            projection.space = appSpace_;
            projection.viewCount = 2;
            projection.views = projectionViews;
            layers.push_back(reinterpret_cast<XrCompositionLayerBaseHeader*>(&projection));
        }
    }

    UpdateHud(now);
    const bool streaming = connected_.load();
    const bool showHud = hud_.Ready() && (!streaming || hudToggled_ || now < hudShowUntilNs_.load());
    if (showHud && frameState.shouldRender)
    {
        layers.push_back(const_cast<XrCompositionLayerBaseHeader*>(hud_.Layer(viewSpace_, streaming)));
    }

    XrFrameEndInfo endInfo{XR_TYPE_FRAME_END_INFO};
    endInfo.displayTime = frameState.predictedDisplayTime;
    endInfo.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
    endInfo.layerCount = static_cast<uint32_t>(layers.size());
    endInfo.layers = layers.data();
    xrEndFrame(session_, &endInfo);

    if (now - lastStatusNs_ > 5'000'000'000)
    {
        lastStatusNs_ = now;
        if (network_)
        {
            const SessionStats stats = network_->GetStats();
            const ReassemblerStats& reassembly = network_->GetReassemblerStats();
            OXRF_LOGI("status: %s, decoder %s, %llu frames shown | lost units %llu, FEC-recovered packets %llu, "
                      "held until keyframe %llu, keyframe requests %llu, reconnects %llu, rx buffer %zu KiB",
                      connected_ ? "streaming" : "looking for the host",
                      decode_ ? decode_->Status().c_str() : "idle", static_cast<unsigned long long>(framesShown_),
                      static_cast<unsigned long long>(reassembly.unitsDropped),
                      static_cast<unsigned long long>(reassembly.fecRecoveredPackets),
                      static_cast<unsigned long long>(stats.droppedUntilKeyframe),
                      static_cast<unsigned long long>(stats.keyframeRequests),
                      static_cast<unsigned long long>(stats.disconnects), stats.videoReceiveBufferBytes / 1024);
        }
        else
        {
            OXRF_LOGI("status: starting");
        }
    }
}

void XrApp::UpdateHud(int64_t nowNs)
{
    // Hold the left stick click ~0.8 s to show/hide the panel while streaming.
    if (leftStickDown_)
    {
        if (leftStickDownSinceNs_ == 0)
        {
            leftStickDownSinceNs_ = nowNs;
        }
        else if (!leftStickHoldHandled_ && nowNs - leftStickDownSinceNs_ > 800'000'000)
        {
            hudToggled_ = !hudToggled_;
            hudShowUntilNs_ = 0;
            leftStickHoldHandled_ = true;
        }
    }
    else
    {
        leftStickDownSinceNs_ = 0;
        leftStickHoldHandled_ = false;
    }

    // Per-second figures.
    const SessionStats stats = network_ ? network_->GetStats() : SessionStats{};
    const uint64_t lost = network_ ? network_->GetReassemblerStats().unitsDropped : 0;
    if (statsWindowStartNs_ == 0)
    {
        statsWindowStartNs_ = nowNs;
        lostAtWindowStart_ = lost;
        keyframesAtWindowStart_ = stats.keyframeRequests;
    }
    else if (nowNs - statsWindowStartNs_ >= 1'000'000'000)
    {
        const double seconds = static_cast<double>(nowNs - statsWindowStartNs_) / 1e9;
        panelFps_ = static_cast<double>(newFramesInWindow_) / seconds;
        panelLostPerSecond_ = static_cast<double>(lost - std::min(lost, lostAtWindowStart_)) / seconds;
        panelKeyframesPerSecond_ =
            static_cast<double>(stats.keyframeRequests - std::min(stats.keyframeRequests, keyframesAtWindowStart_)) / seconds;
        newFramesInWindow_ = 0;
        statsWindowStartNs_ = nowNs;
        lostAtWindowStart_ = lost;
        keyframesAtWindowStart_ = stats.keyframeRequests;
    }

    if (lastHudUpdateNs_ != 0 && nowNs - lastHudUpdateNs_ < 500'000'000)
    {
        return;
    }
    lastHudUpdateNs_ = nowNs;

    PanelStatus status;
    if (!network_)
    {
        status.phase = PanelStatus::Phase::Starting;
    }
    else if (!connected_)
    {
        status.phase = PanelStatus::Phase::Searching;
        for (const LocalInterface& i : ListLocalInterfaces())
        {
            if (!i.up || i.loopback)
            {
                continue;
            }
            int prefix = 0;
            for (uint32_t m = i.netmask; m & 0x80000000u; m <<= 1)
            {
                ++prefix;
            }
            char text[96];
            std::snprintf(text, sizeof(text), "%s %u.%u.%u.%u/%d", i.name.c_str(), (i.address >> 24) & 255,
                          (i.address >> 16) & 255, (i.address >> 8) & 255, i.address & 255, prefix);
            status.networks.emplace_back(text);
        }
    }
    else
    {
        status.phase = PanelStatus::Phase::Streaming;
        {
            std::lock_guard<std::mutex> lock(announceMutex_);
            status.hostName = announce_.serverName;
            status.streamWidth = announce_.encodedWidth;
            status.streamHeight = announce_.encodedHeight;
        }
        status.hostAddress = network_->GetHost();
        status.decoder = decode_ ? decode_->Status() : "idle";
        status.codec = status.decoder.rfind("H.264", 0) == 0 ? "H.264" : "H.265";
        status.refreshHz = announcedRefreshHz_;
        status.framesPerSecond = panelFps_;
        status.frameAgeMs = frameAgeMs_;
        status.lostPerSecond = panelLostPerSecond_;
        status.keyframesPerSecond = panelKeyframesPerSecond_;
        status.lostTotal = lost;
        status.fecRecoveredTotal = network_->GetReassemblerStats().fecRecoveredPackets;
        status.reconnects = stats.disconnects;
        status.wiredLink = stats.connectedOverWire;
    }
    status.receiveBufferKiB = stats.videoReceiveBufferBytes / 1024;
    RenderStatusPanel(status, hudImage_);
    hud_.Upload(hudImage_);
}

int XrApp::Run()
{
    std::string error;
    if (!InitXr(&error))
    {
        OXRF_LOGE("startup failed: %s", error.c_str());
        Shutdown();
        return 1;
    }
    while (!quit_)
    {
        if (exitRequested_.exchange(false))
        {
            if (sessionRunning_)
            {
                xrRequestExitSession(session_);
            }
            else
            {
                break;
            }
        }
        PollEvents();
        if (!sessionRunning_)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }
        RunFrame();
    }
    Shutdown();
    return 0;
}

void XrApp::Shutdown()
{
    StopNetworking();
    if (vk_.device)
    {
        vkDeviceWaitIdle(vk_.device);
        mailbox_.GpuProgress(UINT64_MAX);
        for (FrameSlot& slot : slots_)
        {
            if (slot.fence)
            {
                vkDestroyFence(vk_.device, slot.fence, nullptr);
            }
            slot = FrameSlot{};
        }
    }
    current_.reset();
    decode_.reset();
    hud_.Destroy();
    renderer_.Destroy();
    for (EyeSwapchain& swapchain : swapchains_)
    {
        if (swapchain.handle)
        {
            xrDestroySwapchain(swapchain.handle);
        }
        swapchain = EyeSwapchain{};
    }
    for (int hand = 0; hand < 2; ++hand)
    {
        if (gripSpaces_[hand]) xrDestroySpace(gripSpaces_[hand]);
        if (aimSpaces_[hand]) xrDestroySpace(aimSpaces_[hand]);
        gripSpaces_[hand] = XR_NULL_HANDLE;
        aimSpaces_[hand] = XR_NULL_HANDLE;
    }
    if (actionSet_) xrDestroyActionSet(actionSet_);
    if (viewSpace_) xrDestroySpace(viewSpace_);
    if (appSpace_) xrDestroySpace(appSpace_);
    if (session_) xrDestroySession(session_);
    actionSet_ = XR_NULL_HANDLE;
    viewSpace_ = XR_NULL_HANDLE;
    appSpace_ = XR_NULL_HANDLE;
    session_ = XR_NULL_HANDLE;
    vk_.Destroy();
    if (instance_) xrDestroyInstance(instance_);
    instance_ = XR_NULL_HANDLE;
}

} // namespace oxr::frame
