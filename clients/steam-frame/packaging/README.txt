OXRSys client for the Steam Frame (native SteamOS, arm64)
=========================================================

Install
  1. Copy this folder to the Frame, e.g. /home/steamos/oxrsys-frame
     (scp, adb push, or a USB stick).
  2. Steam > Games > Add a Non-Steam Game > Browse > bin/oxrsys-frame.sh
  3. In that shortcut's Properties > Compatibility, make sure NO Proton/compatibility tool is forced.
  4. Optional launch options, e.g. to reach the Mac over the Frame's USB network link:
       %command% --host <Mac's IP on the usb0 link>
     Without --host the client listens for the OXRSys host's discovery broadcasts and also
     asks the whole network.
  5. SteamVR runs native apps at 72 Hz by default: set 90 Hz for this app under
     SteamVR Settings > Video > Per-Application Video Settings.

On the Mac
  OXRSys must stream in Wi-Fi/network mode (not USB/adb), since the Frame is not an adb device.

Troubleshooting
  ~/oxrsys-frame.log on the Frame has the client log. Useful lines:
    "OpenXR runtime: ..."           the client started inside SteamVR
    "V4L2 decoder ready on ..."     hardware decoding works
    "imported decoder buffer ..."   zero-copy display works
    "connected to ... at ..."       the Mac answered
