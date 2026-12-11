#!/bin/sh
# Launcher for the OXRSys Steam Frame client. Add THIS script to Steam as a non-Steam game
# (Proton off) so SteamVR's OpenXR runtime is used. The client finds the OXRSys host by itself;
# extra arguments go to the client, e.g. --host <ip> to pin one host.
# A log is written to ~/oxrsys-frame.log for troubleshooting.
here=$(cd "$(dirname "$0")" && pwd)
# Linux caps UDP receive buffers at ~208 KiB, too small for keyframe bursts (stutter / black flashes).
# Raise it if passwordless sudo is available; otherwise run once: sudo sysctl -w net.core.rmem_max=8388608
if [ "$(cat /proc/sys/net/core/rmem_max 2>/dev/null || echo 0)" -lt 8388608 ]; then
    sudo -n sysctl -q -w net.core.rmem_max=8388608 >/dev/null 2>&1 || true
fi
exec "$here/oxrsys-frame" "$@" >"$HOME/oxrsys-frame.log" 2>&1
