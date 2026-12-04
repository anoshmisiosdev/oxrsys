# Changes

This file tracks user-facing, integration-facing, and runtime-relevant changes for OXRSys.

## 1.3.0 - TBD

### Added

- Added headset audio from the OXRSys launcher's Core Audio process tap. Taps created inside
  CrossOver only ever capture silence (CrossOver cannot hold the System Audio Recording
  permission), so headset audio needed BlackHole and an output-routing change. The launcher now
  taps the game's own Wine process (or all Mac audio, optionally muting the Mac) and shares the PCM
  through a lock-free shared-memory ring that the runtime reads, with bounded latency, overrun and
  stale-writer detection, and resampling to 48 kHz. New key `headset_audio_source` =
  `auto`/`tap`/`loopback` (default `auto`: the ring when live, BlackHole otherwise).
- Added headset audio over Wi-Fi. Clients advertising `CLIENT_CAPABILITY_UDP_AUDIO` receive
  `AudioPacketHeader` datagrams on UDP 9947; the Quest client does so. Audio was USB-only before.

- Added real controller velocity reporting through `XrSpaceVelocity`. `xrLocateSpace` previously
  answered every velocity query with `velocityFlags = 0` (spec-legal "no data"), so games that read
  controller speed rather than differentiating poses themselves saw no motion — UNDERDOGS and other
  boxing titles never registered fast punches, because hand positions were correct while the
  reported speed was always zero. The runtime now derives controller velocity from a finite
  difference of the two most recent raw tracking samples and reports it in the base space's frame.
  The value is deliberately undamped, so a punch is reported at its true instantaneous speed.
  Reference spaces stay static, the head keeps its existing prediction/jitter handling untouched,
  and when no velocity is known the runtime still reports none rather than a fabricated value.
- Added quad composition layer support. `XR_TYPE_COMPOSITION_LAYER_QUAD` was previously validated
  and then discarded, so applications were told the layer had been accepted and nothing was ever
  drawn. Quad layers are now composited over the projection layer on the GPU in submission order,
  honouring the quad's space and pose, its size in metres, `eyeVisibility`, the `subImage`
  swapchain/array index/`imageRect`, and both the source-alpha and unpremultiplied-alpha blend
  flags. Head-locked (`XR_REFERENCE_SPACE_TYPE_VIEW`) quads are pinned to the submitted view poses
  so they do not swim against the scene. Quads are drawn before downscaling, format conversion, and
  foveated packing, so the foveated encoding path carries them too.
- Added first-class macOS `arm64` and `x86_64` CI lanes plus universal release packaging with
  architecture validation for the runtime and OXRSys Home.
- Added a macOS/iOS simulator build lane covering the Cardboard-style stereo viewer and ARKit
  tracking integration, alongside the visionOS and Android client builds.
- Added direct IPv4/hostname discovery to the visionOS client. It sends a bounded one-byte unicast
  request on the control port and connects only after the runtime returns a complete
  `ServerAnnounce`, providing a fallback when broadcast discovery cannot use Apple's restricted
  multicast entitlement.
- Added a visionOS "Emulate controllers" toggle so controller-only PCVR games are playable without physical spatial controllers: hand-tracking gestures synthesize VR controllers (index pinch → trigger, middle/ring pinch → face buttons, three-finger curl → grip, wrist → 6DOF pose), and when an Xbox-style gamepad is connected the hand pose plus gamepad buttons/sticks/triggers emulate Meta Touch controllers (compatibility mode takes priority). Emulated controllers are corrected to the Meta/Touch orientation and flow through the existing tracking path.
- Added headset contrast-adaptive sharpening: a `client_sharpening` (0.0-1.0) server setting is carried to the client in the announce, and the visionOS client applies a near-free luma-only contrast-adaptive sharpen in source (video) space — four extra luma taps in the same pass, no second render pass and no added latency — with a matching SwiftUI Home slider.
- Added foveated-stream decode to the visionOS client: it now advertises `CLIENT_CAPABILITY_FOVEATED_ENCODING` and inverse-warps the server's AADT layout in the fragment shader using a closed-form inverse of the server warp (exact to fp32, replacing per-pixel bisection), so `foveated_encoding_preset` takes effect on Vision Pro (previously the client did not advertise support, so the server sent non-foveated video).
- Added per-device render-resolution presets: `render_device = "quest2" | "quest3" | "avp"` selects the per-eye render resolution the runtime advertises to the app (1440x1584 / 1512x1680 / 3024x3360), with matching SwiftUI Home controls. The default (`quest3`) matches the previous fixed 1512x1680; use the existing `resolution_scale` to trim how much of it is encoded and streamed.
- Added negotiated 10-bit H.265 streaming: the visionOS client advertises HEVC Main10 decode support, the runtime requests Main10 only when `streaming.encoder_10bit = true`, the selected codec is H.265, and the connected client supports it, and SwiftUI Home exposes the setting. H.264 and legacy clients remain on the 8-bit path.
- Improved the visionOS control window with explicit discovery and connection states, optional automatic immersive entry, immersive re-entry and disconnect actions, configurable window visibility while immersed, and visible-hands control.
- Added runtime video codec selection with `streaming.video_codec = "h265"`, `"h264"`, or `"auto"`, plus matching SwiftUI Home controls.
- Added conservative codec capability negotiation through `ClientConnect.supportedCodecs`, keeping legacy clients H.265-only while allowing H.264-capable clients to opt in.
- Added H.264 decode support to the Android VR client and shared Apple streaming path, with Android, Apple simulator, and visionOS clients advertising H.264/H.265 while keeping H.265 preferred.
- Added a codec-aware VideoToolbox decoder for Apple clients, including H.264 SPS/PPS and H.265 VPS/SPS/PPS parameter-set handling.
- Added protocol v1.2 stream reconfiguration (`StreamConfigUpdate/Ack`) for reliable USB TCP, dynamic encoded-resolution profiles for `abr_mode = "full"`, global passthrough config with app-driven OpenXR alpha blend/source-alpha detection, headset passthrough support/readiness status, occlusion/spatial config gates, a reserved optional spatial TCP channel on `9948`, and matching SwiftUI Home controls and status display.
- Added runtime status fields for configured bitrate versus effective client-capped bitrate, and for requested/active foveated encoding state so Home can show when a preset is inactive because of `resolution_scale` or client support.
- Added a native USB ADB backend to SwiftUI Home so Quest USB reverse setup can run without Android Studio, the Android SDK, Homebrew, or an `adb` executable.
- Added Settings-based Internal/Custom ADB selection to SwiftUI Home, including editable custom executable paths and auto-detected external `adb` prefills.
- Added bounded world-space reprojection to the visionOS viewer, applying exact rotation and
  translation from each frame's runtime render pose to the live head pose against the shared 2 m
  reprojection plane.
- Added `oxrsys-encoder-helper`, a native `arm64` VideoToolbox encoder process that gives an
  `x86_64` runtime under Rosetta (for example inside CrossOver) the hardware encoder VideoToolbox
  refuses it in-process for H.265. It encodes H.265 Main, H.265 Main10, and H.264 Main from the
  runtime's compose IOSurfaces, shared zero-copy as Mach send rights, and returns Annex-B NAL units
  over a versioned Unix-socket protocol. It is built with the runtime, is always `arm64`, and ships
  next to the runtime dylib in every package, universal and `x86_64` included.
- Added `streaming.encoder_helper = "auto" | "true" | "false"` (default `"auto"`) and
  `streaming.encoder_helper_path` (default empty, meaning the helper next to the runtime dylib).
  `auto` uses the helper only when a VideoToolbox query reports no hardware encoder for the
  negotiated codec in the runtime's own process, so native `arm64` hosts, H.264 under Rosetta, and
  AV1 stay in-process. Any helper failure, including its death mid-stream, falls back to the
  in-process encoder without ending the stream.

### Changed

- The in-process VideoToolbox session now requires the hardware encoder when VideoToolbox reports
  one for the negotiated codec, retrying without the requirement only if that create fails, and the
  runtime log states whether the session it got is hardware or software.
- Made the visionOS connection flow seamless, matching the Android client: discovery starts automatically on launch, a discovered server is connected to immediately (entering the immersive view remains a separate preference), and losing the stream returns to discovery and reconnects instead of holding a frozen frame. A user-initiated disconnect still stays disconnected.
- Fixed the visionOS first connection often needing a reconnect before tracking worked: the ARKit session now starts when the stream comes up instead of when the immersive space opens, so the renderer no longer queries a world-tracking provider that has not started yet (previously the first frames had no device anchor and were never presented).
- Focused the host runtime exclusively on macOS with Metal, Vulkan/MoltenVK, and VideoToolbox, while
  retaining Quest/Pico, visionOS, and macOS/iOS streaming clients.
- Flattened client sources into `clients/{home,simulator,visionos,android-vr,shared}` and made the
  SwiftUI Home app the single desktop frontend.
- The visionOS client now measures real decode-to-photon latency (renderer pickup wait + in-flight queue + compositor present) per displayed frame and reports it in place of the previous one-refresh compositor guess, so the runtime's pose-prediction horizon covers the actual client display path; the displayed-frame-age field is now populated too.
- The visionOS client now reports measured head linear/angular velocity (differenced from consecutive ARKit samples with light smoothing) in the tracking packet, activating the runtime's preferred client-velocity path for bounded pose prediction instead of its noisier finite differencing of received UDP poses — frames arrive rendered closer to the actual head position.
- Extended visionOS reprojection from rotation-only to a full 6-DOF planar timewarp: the echoed render-pose position (previously discarded) is now kept, and the fragment shader compensates head translation against the shared 2 m reprojection plane for the entire render-to-display latency — up/down/sway no longer lags the full round-trip. Includes the per-eye rotation-induced offset (IPD lever arm) and a clamped delta so a bad pose match cannot distort the warp.
- Replaced the deprecated `LayerRenderer.Drawable.View.tangents` API (visionOS 2.0) with frustum tangents derived from `computeProjection`, keeping the exact (left, right, up, down) magnitudes used by the reprojection shader and the FOV sent to the runtime.
- Marked the visionOS decode/render helper state types `nonisolated` so their off-main access (decode callback, render actor, UDP threads) compiles cleanly under the target's MainActor default isolation, silencing the Swift concurrency warnings. Behavior is unchanged — the types were already lock-guarded `@unchecked Sendable`.
- Reduced visionOS present latency by ~1 frame by lowering the immersive renderer's in-flight buffer count from 3 to 2; the CompositorServices frame clock is the pacer, so the third buffer only added latency for a video blit.
- Reduced visionOS decode latency by preferring the VideoToolbox hardware decoder and enabling real-time decode, and by splitting received NAL units in place instead of copying each whole frame into an array on the decode path.
- Corrected visionOS streamed-video color conversion by defining a BT.709 SDR encoder contract and expanding VideoToolbox limited-range YCbCr with exact 8-bit and 10-bit code ranges before RGB conversion, restoring proper black levels and color balance without changing stream bandwidth.

- Updated the Quest/PICO shell to keep passthrough active only when global passthrough is enabled and the headset reports `XR_FB_passthrough` support, while keeping app alpha-blend passthrough behind the explicit `app_alpha_blend_passthrough` opt-in instead of the normal passthrough toggle. Protocol alpha/source-alpha frames can reveal the passthrough underlay; black-key alpha is limited to an explicit compatibility fallback.
- Updated SwiftUI Home setup flows with first-launch runtime registration guidance, automatic USB reverse configuration when USB is selected, packaged-runtime manifest preference, and native ADB host-server protocol support before falling back to an external `adb` executable.
- Updated documentation for the macOS-only runtime, dual host architectures, protocol v1.2,
  passthrough/MR, native ADB setup, simulator, and visionOS reprojection.

### Fixed

- Fixed Vulkan sessions on conformant Vulkan-on-Metal drivers such as Mesa KosmicKrisp (used by
  shadPS4 on macOS). Color swapchains required `VK_EXT_metal_objects`, which only MoltenVK offers,
  and the v2 device creation always enabled `VK_KHR_portability_subset` and `VK_EXT_metal_objects`,
  so `vkCreateDevice` failed. Drivers without Metal objects now export each image's dedicated memory
  as an `MTLHeap` through `VK_EXT_external_memory_metal`, and the runtime places a matching
  `MTLTexture` on it; the v2 path enables only the extensions the device offers. Vulkan swapchains
  also accept `XR_SWAPCHAIN_USAGE_TRANSFER_DST_BIT` now, for applications that copy their view into
  the OpenXR image.
- Fixed quad layers over tiny eye images being reduced to a single texel. OpenVR games show
  loading screens and cutscenes as an overlay over 1x1 black eye textures (HITMAN 3 through
  OpenComposite); quads were composited at the eye image's own size, so the headset showed black.
  The quad composite is now at least the encoded eye size, with the eye image scaled behind it.
- Fixed the Quest client showing every stream washed out (lifted blacks, flattened midtones,
  "like 10-bit on an 8-bit panel"). The stream carries sRGB-encoded values and the client's eye
  swapchains are `GL_SRGB8_ALPHA8`, which sRGB-encode on write, but the blit wrote the sampled
  values directly, encoding them a second time (code 16 displayed as ~74, mid-grey 128 as ~193).
  The blit now converts to linear before writing. It also undoes the external sampler's
  limited-range expansion when the decoder reports full-range output (the host's software HEVC
  fallback), which the sampler ignores. Verified with `tools/color` on a Quest 2: codes 16/32/64/
  128/192/235 now display as 17/32/66/131/196/241 on both the hardware-helper (limited range) and
  software (full range) encode paths.
- Fixed applications that read the projection once at startup (OpenVR games through
  OpenComposite, e.g. HITMAN 3) seeing a different view than the headset displays. Before a
  streaming client connected, the runtime reported a placeholder symmetric FOV and 63 mm IPD, and
  the encoder showed every eye image as if it had been rendered with the client's FOV: the image
  was shifted outwards in each eye (about 10.75 degrees on a Quest 2), which reads as double
  vision. The runtime now saves the last FOV/IPD a client reported (`headset_view.txt` in the
  state directory) and reports it from session start, and the encoder reprojects any eye submitted
  with a `fov` other than the display's onto the display FOV (black where nothing was rendered).
- Fixed seated applications ending up under the floor. `LOCAL` sat at the floor until the first
  streamed head pose and was then re-anchored at the head, so an application's first head pose in
  `LOCAL` was 1.6 m up and later dropped to about 0 without notice; games that calibrate from the
  first pose kept the wrong height. `LOCAL` is now anchored at the default head pose from the
  start, the re-anchor on the first tracking packet queues
  `XrEventDataReferenceSpaceChangePending` for `LOCAL` (and `LOCAL_FLOOR`), and while a streaming
  server waits for its first client the head pose is valid but no longer reported as tracked.
- Fixed an `x86_64` runtime under Rosetta silently encoding H.265 on VideoToolbox's software
  encoder (about 20-34 ms per frame, over the 11.1 ms budget at 90 Hz) with nothing in the log to
  say so. H.265 now reaches the hardware encoder through the native `arm64` helper.
- Fixed VideoToolbox's software HEVC encoder signaling full-range video, against the limited-range
  stream contract, when it encodes directly from the BGRA compose surface. Software sessions,
  which a Rosetta host falls back to when the encoder helper dies, now encode a BT.709 video-range
  4:2:0 conversion of each frame, so the stream stays limited range on every encode path.
- Fixed intermittent visionOS immersive-entry stalls and compositor terminations by waiting for a
  reusable GPU slot before acquiring a finite-pool frame, reducing the shared-event wait from 10
  seconds to 10 milliseconds, and presenting startup frames without pose adjustment when ARKit has
  not produced a device anchor yet instead of abandoning their queried drawables.
- Fixed Blender 5.1+ VR session startup on macOS by accepting Metal swapchains that declare
  `XR_SWAPCHAIN_USAGE_TRANSFER_DST_BIT` for their final view blit.
- Fixed the clipped and overlapping layout of the macOS simulator "Viewer Settings" sheet.
- Fixed a race in visionOS tracking setup where a session start superseded by a reconnect could still run its stale provider array against the new ARKit session, leaving a dead provider inside a live session — observed as hand tracking reporting "provider is not running" for an entire session while world and accessory tracking worked. Session starts now carry a generation that is re-checked after each suspension point.
- Fixed the visionOS client getting stuck immersed after a connection was lost: a single state change notified several observers at once, so two concurrent `openImmersiveSpace`/`dismissImmersiveSpace` calls could overlap and leave the space open with nothing driving it, while the render loop kept submitting drawables against stopped ARKit providers at full frame rate. Presentation transitions are now serialized, and the render loop idles while nothing is streaming.
- Fixed the Apple streaming decoder never recovering when VideoToolbox invalidates the decompression session (`kVTInvalidSessionErr`/`-12903`), which the system does when the app loses its foreground or immersive privilege. Every later frame failed with the same status indefinitely while video kept arriving, leaving the headset on a frozen frame until the stream itself stopped; the decoder now rebuilds the session from the retained parameter sets, waits for a keyframe, and rate-limits the rebuild.
- Fixed visionOS stream watchdogs only observing network delivery, so a dead decode pipeline was invisible to them and later misreported as "Server stopped streaming". Video arriving with no frames decoding for five seconds is now detected on its own and drops the connection so it can be re-established with a fresh decoder and ARKit session.
- Fixed visionOS spatial controller buttons going dead after reconnecting while tracking kept working: button state was read from the `GCController` captured when the accessory was created, which goes stale when a controller drops and reconnects. Inputs are now read from the currently connected controller for that hand.
- Fixed streamed controllers appearing frozen at the world origin when the client leaves the aim pose unset: the runtime only treated an all-zero quaternion as "no aim pose", but the Swift packet defaults aim rotation to identity, so it used a zeroed aim pose instead of falling back to the grip pose. Identity-rotation-at-origin is now also treated as unset.
- Fixed the visionOS client never sending a controller aim pose; spatial controllers that publish a distinct aim location (PSVR2 Sense) now report it, and controllers without one continue to fall back to the grip pose.
- Fixed controller interaction-profile reporting so standard OpenXR apps (e.g. Unity with the Oculus Touch controller profile) receive controller input from Meta Quest / PICO headsets. `xrGetCurrentInteractionProfile` now returns the most-specific profile from the runtime's compatibility list that the application actually suggested bindings for (per the OpenXR spec), instead of a device-specific profile the app never bound — the latter made clients treat the controllers as absent even though input was already being routed. Falls back to `XR_NULL_PATH` when the app bound none.
- Contained decode-error corruption on the Apple streaming clients: after a decode failure the decoder drops inter frames and re-requests a keyframe until an IRAP (H.265) or IDR (H.264) arrives, so packet loss shows a brief clean freeze instead of propagating green/blocky corruption.
- Fixed a potential visionOS black screen when the server streams 8-bit H.265 while the client requests a 10-bit decode surface, by falling back to an 8-bit output surface when 10-bit session creation is rejected; the renderer already selects its color conversion from the buffer's actual pixel format.
- Fixed SwiftUI Home USB ADB readiness oscillation by moving USB refresh/setup off the view update path, ignoring stale ADB results after source or device changes, preserving verified reverse ports across transient mapping-read failures, and running persisted USB startup reverse setup only once.
- Fixed Quest shader upscaling sampling so edge-aware neighbor taps stay inside the visible decoded region for each eye instead of sampling the opposite eye, decoder padding, or cropped pixels.
- Fixed Quest passthrough alpha handling so black/dark VR content is no longer treated as transparent by default; only protocol alpha frames use shader alpha unless an explicit compatibility fallback is added.
- Fixed Quest refresh-rate reporting before `ClientConnect` by reading the active display rate after the async Meta refresh request and logging requested versus negotiated rates on both client and server.
- Fixed Quest Android release sideload stability by making `assembleRelease` a debug-signed,
  debuggable stable APK with conservative native flags, and by adding `assembleOptimizedRelease` for
  diagnosing the old optimized/non-debuggable profile.
- Fixed a Unity editor crash on session shutdown by invalidating stale VideoToolbox encode callbacks before the streaming server is destroyed and by catching callback exceptions inside the encoder.
- Fixed the visionOS viewer black screen and doubled AR view by sharing one ARKit world-tracking session between the tracking manager and the immersive renderer, and clearing the drawable depth buffer so the visionOS compositor has a surface to reproject.
- Fixed visionOS eye projection by sending the device's real per-eye FOV and IPD to the runtime, so it renders a matching frustum instead of the symmetric fallback that made the projection look wrong.
- Fixed Vision Pro head-rotation jitter at the source by tagging each streamed frame with the exact head pose captured at `xrLocateViews`, and by dropping out-of-order or duplicate UDP tracking packets before finite-difference prediction.

### Removed

- Removed the non-macOS host runtime backends, their build options and tests, and the portable
  desktop frontend. Released history below remains unchanged.

### Known Limits

- Host runtime support is limited to macOS. Physical Intel Mac, Quest/Pico, Vision Pro, and iPhone
  qualification remains a release gate even when automated builds are green.
- Vulkan automation is limited to building the path, loader/dispatch checks, and the generic
  bounded `HostFence` wait contract. Real MoltenVK image export, fence completion, and streaming
  from a Vulkan OpenXR application remain manual release gates.

## 1.2.0 - 2026-06-19

### Added

- Added `wired_camera_monitor` (default on): the runtime starts the wired headset helper with its tracking-camera window, with a toggle in both Home apps; the helper now keeps Monado's driver and SLAM messages in `oxrsys-headset-helper-driver.log` when it has no terminal.
- Added `drivers/tools/wmr_btstack`, which pairs 1st-gen Windows Mixed Reality motion controllers on a separate USB Bluetooth adapter through BTstack (macOS's Bluetooth can't pair them) and relays them to the wired headset helper over a Unix socket; the `wired_controller_adapter` config key makes the helper start it, and SwiftUI Home gains a Motion Controllers group with adapter detection, controller status, pairing, and forgetting (Qt Home exposes the key).
- Added Linux-first Qt frontends under `clients/Qt/`, including Qt Home, a standalone Qt simulator, and a reusable simulator widget.
- Added Qt Home support for compatible app launching, selected-runtime registration on Linux, runtime TOML editing, runtime activity/status display, custom ADB selection, USB reverse mapping setup, and asynchronous transport readiness checks.
- Added Qt simulator video preview with FFmpeg when available, tracking-only fallback when FFmpeg is unavailable, mouse-driven synthetic head tracking, frame-loss/FEC status, and keyframe recovery requests.
- Added Linux Vulkan/FFmpeg runtime scaffolding, portable platform helpers, portable socket helpers, and platform-specific config/state directory support.
- Added first-pass Windows layout and portability scaffolding while keeping the Windows runtime backend non-gating for this release.
- Added canonical shared protocol headers under `common/protocol/include/oxrsys/protocol/`.
- Added centralized product versioning in `config/OXRSysVersion.xcconfig` for CMake, Xcode, and Android consumers.
- Added macOS package and distribution helpers: `scripts/macos_build_package.sh` and `scripts/macos_sign_notarize.sh`.
- Added the `net.demonixis.oxrsys-unity` Unity Package Manager package with editor runtime selection and a macOS Player OpenXR loader postprocessor.
- Added runtime tests for portable platform behavior, streaming frame queue replacement, Vulkan dispatch, expanded input handling, protocol layout, runtime status, and loader-backed API behavior.
- Added server-selected headset refresh controls, foveated encoding presets, headset client foveation override presets, Quest shader upscaling controls, and reserved headset-audio configuration to SwiftUI Home and Qt Home.
- Added protocol v1.1 trailing fields for server feature flags, client capability flags, foveated encoding parameters, client foveation, client upscaling, and reserved headset speaker audio.
- Added ALVR-style AADT foveated encoding math, a Metal encoder preprocessing shader, and Quest shader-side foveated-encoding decompression.
- Added a Quest edge-aware shader upscaling path without requiring the proprietary Snapdragon SDK.
- Added configurable Quest client reprojection modes (`off`, `pose`, `pose_warp`) for short decode/network gaps, with displayed-frame-age and reprojection counters in latency reports and runtime status.
- Added a local Quest/PICO shell that replaces standby/loading color clears with a 3D grid, upright status panel, reset button, optional `XR_FB_passthrough` mode, controller laser interaction, hand laser/pinch interaction, and visible hand-joint markers.
- Added a runtime ABR controller with `off`, `bitrate`, and `full` modes, sliding-window hysteresis, fast bitrate downshift, slow recovery, and profile reporting for future session-safe resolution/foveation/upscaling transitions.
- Added `drivers/`: the Monado Windows Mixed Reality headset driver built on macOS from a commit-pinned upstream checkout, with a hidapi HID backend, hidapi-based headset enumeration, and the `oxrsys_wmr_probe` bring-up tool that prints IMU orientation. Not yet connected to the OpenXR runtime.
- Added `oxrsys_wmr_display`, which captures a Windows Mixed Reality headset's panel as a macOS display and renders an IMU-driven, distortion-corrected stereo test scene onto it with Metal, with a `--simulate` mode for checking the render path without hardware.
- Added `wmr_edid_override.py`, which writes the macOS display override that stops macOS hiding WMR panels as non-desktop head-mounted displays.
- Added a wired-headset runtime backend (`WiredHeadset`, `wired_headset = true`): a Windows Mixed Reality headset replaces the streaming client, the runtime recommends the panel's eye size, paces at its refresh rate, takes orientation from its IMU, and presents projection layers on the panel through the lens distortion warp. Plus `oxrsys_wmr_xr_smoke`, a native OpenXR client for checking it end to end.
- Added `oxrsys-headset-helper`, a native process that owns the wired headset: it captures the panel's display so no other window can appear on it, runs the driver and tracking, shows a head-tracked lobby between sessions, and receives game frames zero-copy over shared IOSurfaces. The runtime's wired backend is now a socket client of it (no USB, driver or AppKit in the game process), which makes wired headsets work from x86_64 Wine processes.
- Added orientation-only controller support to the wired backend: Windows Mixed Reality motion controllers over Bluetooth (or the Reverb G2 / Odyssey+ radio) and PlayStation Move controllers (ZCM1/ZCM2) through Monado's drivers, with an arm-model position and inputs mapped onto the streaming packet; `oxrsys_wmr_probe --controllers` and `--psmove` print their state. An `OXRSYS_WMR_OPENCV` option prepares for camera-based positional tracking.
- Added 6DoF head tracking for the wired headset through Monado's SLAM tracker and a Basalt VIT plugin: `drivers/tools/build_basalt.sh` builds `libbasalt.dylib`, the headset helper loads it when found (`wired_vit_library`, `--vit-library`, `OXRSYS_VIT_LIBRARY`; `wired_position_tracking = false` keeps IMU-only tracking), runs it with Basalt's WMR pipeline profile and a calibration file generated from the headset's own calibration, holds the head at the fixed eye height until the estimate has settled, and the runtime learns the tracking kind and position flag from `HeadsetInfo`. The runtime now also passes `wired_display_id` and `wired_eye_height_m` to the helper. Also `oxrsys_wmr_probe --snapshot DIR` (one frame per tracking camera) and a camera tap for observing frames next to the trackers.
- Added a Headset section to the SwiftUI Home and Qt Home Streaming tabs that selects between streaming clients and a wired Windows Mixed Reality headset (`wired_headset`), edits `wired_eye_height_m` and `wired_display_id`, and shows the wired setup notes (USB + video cable, EDID override, Bluetooth motion controllers or PS Move). Runtime activity now labels the `wired` transport and `wmr` device type.
- Added a camera monitor to `oxrsys-headset-helper` (`--monitor` / `OXRSYS_HEADSET_MONITOR=1`): a desktop window showing both headset tracking cameras with the features Basalt tracks (depth-coloured, tracked vs. new), the sphere-tracked PS Move projected into camera 0, and tracking status. The features come through `liboxrsys-vit-monitor.dylib`, a VIT plugin shim that forwards to the real library and records the pose features.

### Changed

- Moved the repository toward the OXRSys cross-platform layout, including `clients/Android/android-vr/`, `clients/Apple/common/`, and `clients/Qt/`.
- Changed the runtime graphics plumbing to use typed `GraphicsContext` and `FrameSource` data across sessions, swapchains, streaming, and encoders.
- Kept Vulkan loader usage app-owned: the runtime resolves Vulkan entry points from the application-provided dispatch path or already-loaded process symbols without directly linking or loading the Vulkan loader.
- Reworked streaming frame submission around a latest-frame-only queue so replacing a pending frame releases its backend resources.
- Expanded runtime configuration reload behavior for dynamic streaming values while keeping initialization-time resources restart-bound.
- Raised the shared streaming bitrate range to `1` through `200` Mbps and allowed clients to send `ClientConnect.maxBitrateMbps = 0` to defer to the server-configured bitrate.
- Updated Apple and Qt simulator clients to avoid imposing their own bitrate cap.
- Updated Apple and Qt simulator clients to own simulator vertical FOV and send it through tracking eye-FOV metadata instead of exposing it through Home runtime config.
- Updated headset client foveation to default to `auto`, moved headset-side options into dedicated Home sections, and made Quest/PICO `XR_FB_foveation` apply only when Home sends an explicit override.
- Updated the streaming protocol to carry render-pose metadata per frame and to store the final FEC group packet payload size in the existing video header padding.
- Updated Quest/PICO controller profile handling to stay profile-aware instead of falling back globally to `KHR simple_controller`.
- Reworked Android VR client transport handling to prefer USB ADB reverse TCP when available, fall back to WiFi UDP discovery, request the build-configured display refresh rate before discovery, and advertise the headset OpenXR system name.
- Updated the Android VR client to request the server-announced refresh rate after discovery, report the active headset rate, advertise streaming capabilities, and apply server-selected client foveation/upscaling options.
- Updated runtime video dispatch so encoded frames pass through a bounded sender queue before WiFi/USB transport writes, keeping socket backpressure out of encoder callbacks.
- Updated the Quest USB ADB client to defer bitrate limits to the server/Home configuration instead of imposing an extra 100 Mbps cap.
- Updated the Quest decoder path to drain MediaCodec output on a decoder thread instead of the XR frame loop.
- Updated the Quest MediaCodec input sizing to keep bounded headroom for high-bitrate foveated-encoding IDR frames.
- Updated the Quest video shader to run foveated decompression once per pixel and linearize upscale neighbor taps instead of repeating binary-search warps for each tap.
- Updated the Quest/PICO shell to pause passthrough, stop local shell interactions, and release shell GL resources while streaming video is actively rendered.
- Updated SwiftUI Home and Qt Home with ABR and Quest client reprojection controls plus runtime status display for frame age, ABR state, and reprojection reuse.
- Updated FFmpeg encoder preset mapping so Linux scaffolding maps `speed`, `balanced`, and `quality` to low-latency FFmpeg presets instead of always using `ultrafast`.
- Updated macOS Home for direct distribution workflows, selected-runtime app launching, runtime registration, package-compatible runtime paths, runtime activity display, and shared Developer simulator integration.
- Updated visionOS streaming behavior around the minimal search window, automatic immersive entry on stream connection, head/hand tracking, and first-pass tracked accessory controller data.

### Fixed

- Fixed head tracking being dropped entirely over the USB/ADB transport for clients built before the aim-pose fields were appended to `TrackingPacket`. The TCP tracking read loop gated on `payload.size() >= sizeof(TrackingPacket)`, so when the struct grew from 1008 to 1064 bytes every record from an older client was silently discarded: the connection reported "tracking client connected", but no packet was ever stored, `TrackingReceiver::IsReceiving()` stayed false, `InputManager::UpdateFromStreaming()` never ran, and `xrLocateSpace` served the default head pose forever (no 6DoF). All transports now share `oxr::protocol::IsAcceptableTrackingPayloadSize()`, which accepts any packet down to `TRACKING_PACKET_MIN_WIRE_SIZE` and zero-fills the newer fields. The same stale check in the wired-headset reader is fixed too.
- Fixed `xrLocateSpace` and `xrLocateViews` asserting the `TRACKED` bits for a head pose that was not actually being tracked. The pose stays `VALID` (apps still get a usable pose), but `ORIENTATION_TRACKED`/`POSITION_TRACKED` are now reported only while head tracking is live — not before the first tracking packet arrives and not after the streaming client disconnects. Space velocities follow the same rule.
- Fixed controller interaction-profile reporting so standard OpenXR apps (e.g. Unity with the Oculus Touch controller profile) receive controller input from Meta Quest / PICO headsets. `xrGetCurrentInteractionProfile` now returns the most-specific profile from the runtime's compatibility list that the application actually suggested bindings for (per the OpenXR spec), instead of a device-specific profile the app never bound. Also serves `/input/aim/pose` from a streamed aim pose, thresholds analog grip/trigger for boolean actions, emits `XrEventDataInteractionProfileChanged`, and fixes a client crash on reconnect. (cherry-picked from develop)
- Fixed Metal streaming frame snapshots so the async encoder reads a release-time staging texture instead of a swapchain slot that the app may already have reused.
- Fixed side-by-side swapchain eye packing by honoring `subImage.imageRect` when compositing each eye for video encode (Unreal Engine and similar clients).
- Fixed server-side foveated encoding on Metal by running the AADT pass through a compute shader into a private GPU scratch texture before blitting into the VideoToolbox pixel buffer, avoiding render-encoder validation aborts on the first encoded frame.
- Fixed Quest connection recovery when a server is discovered but no first video frame arrives, returning the client to discovery/retry instead of leaving the standby/loading screen stuck.
- Fixed controller pose handling so streaming packets only update controller poses when the corresponding controller-active flag is present.
- Fixed float action aggregation so bidirectional axes such as thumbsticks preserve negative deflection instead of being clamped by `std::max()`.
- Fixed hand tracking and hand-interaction coexistence so hand bindings remain available while controller bindings keep priority for shared actions.
- Fixed Quest hand tracking ingestion by feeding real `XR_EXT_hand_tracking` joints from the Android client into the runtime.
- Fixed USB ADB reverse TCP reconnect behavior so closed control/video sockets or video stalls return the Android client to discovery/retry without relaunching the client.
- Hardened Quest USB TCP sends with bounded socket behavior and stale video dispatch cleanup so failed sends do not block encoder callbacks or `Session::EndFrame()`.
- Hardened Quest receive hot paths by reusing TCP/UDP reassembly buffers, avoiding per-packet receive timeout updates, and making USB tracking sends best-effort/non-blocking.
- Hardened Quest headset foveation shutdown by detaching the foveation profile from swapchains before destroying it.
- Hardened runtime-managed Quest logcat capture so it remains optional, bounded, and best-effort during startup.
- Fixed render-pose matching on headset clients so decoded frames are submitted with the pose used to render that frame.
- Fixed Quest refresh-rate reporting by trusting the successful `xrRequestDisplayRefreshRateFB` value instead of immediately querying the asynchronous runtime readback.
- Filtered known macOS `linkd.autoShortcut` App Intents diagnostics from Home captured app logs.
- Fixed and covered `xrLocateSpacesKHR` as an alias for the OpenXR 1.1 `xrLocateSpaces` entry point.

### Documentation

- Reworked platform documentation for build, install, architecture, protocol, Quest/PICO, macOS Home, Qt Home, simulator, visionOS, and testing/conformance workflows.
- Documented current Linux, Windows-scaffold, macOS package, Unity, USB ADB, protocol, and CTS expectations.

### Known Limits

- Linux video streaming still needs real Vulkan image readback before it can be treated as feature-complete.
- Windows remains layout and portability scaffolding only for this release.
- PICO and headset-specific controller/hand tracking behavior still needs regular hardware validation.
- Headset speaker audio has protocol/config scaffolding but no active runtime capture/playback pipeline yet.

## 1.1.0 - 2026-05-26

### Added

- Added first-pass Quest USB streaming through ADB reverse TCP.
- Added macOS Home workflows for compatible app discovery, app launching with `XR_RUNTIME_JSON`, runtime settings, USB readiness guidance, and active runtime/app status.
- Added Developer Mode in the macOS Home app with integrated simulator access and live streaming statistics.
- Added a shared Apple simulator package used by the standalone simulator and the integrated Home simulator.
- Added a build-configured Android display refresh-rate request path.

### Changed

- Renamed and documented the project as OXRSys.
- Clarified USB streaming setup, runtime launch workflows, and companion/Home app behavior in the README and docs.
- Updated Xcode project metadata and the release version for `1.1.0`.

## v1.0.0 - 2026-05-14

### Added

- Initial OpenXR runtime implementation for macOS with Metal swapchains, runtime manifest generation, configuration loading, streaming server plumbing, input/action handling, hand tracking scaffolding, and loader-backed runtime tests.
- Initial Android OpenXR streaming client with network receive, H.265 decode, tracking return, and Quest-oriented native activity setup.
- Initial Apple simulator, iOS stereo viewer workflow, and first-pass visionOS viewer.
- Initial streaming protocol, FEC codec, latency reporting, control channel, and project documentation.
