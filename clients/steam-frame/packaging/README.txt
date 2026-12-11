OXRSys client for the Steam Frame (native SteamOS, arm64)
=========================================================

Install
  1. Copy this folder to the Frame, e.g. /home/steamos/oxrsys-frame
     (scp, adb push, or a USB stick).
  2. Steam > Games > Add a Non-Steam Game > Browse > bin/oxrsys-frame.sh
  3. In that shortcut's Properties > Compatibility, make sure NO Proton/compatibility tool is forced.
  4. Nothing to configure: the client finds OXRSys by itself. It listens for the host's
     broadcasts and scans every network the Frame is on (Wi-Fi and the USB network link).
     Only if your network blocks device-to-device traffic, pin the Mac with a launch option:
       %command% --host <Mac's IP>
  5. Stutter or black flashes? SteamOS limits network receive buffers to ~208 KiB, which drops
     packets on keyframes. Once per boot, in a terminal (Desktop Mode / ssh):
       sudo sysctl -w net.core.rmem_max=8388608
     The log line "video receive buffer is only ... KiB" tells you this applies.
  6. SteamVR runs native apps at 72 Hz by default: set 90 Hz for this app under
     SteamVR Settings > Video > Per-Application Video Settings.

On the Mac
  OXRSys must stream in Wi-Fi/network mode (not USB/adb), since the Frame is not an adb device.

Troubleshooting
  ~/oxrsys-frame.log on the Frame has the client log. Useful lines:
    "OpenXR runtime: ..."           the client started inside SteamVR
    "V4L2 decoder ready on ..."     hardware decoding works
    "imported decoder buffer ..."   zero-copy display works
    "connected to ... at ..."       the Mac answered
