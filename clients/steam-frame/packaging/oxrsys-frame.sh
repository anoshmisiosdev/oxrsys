#!/bin/sh
# Launcher for the OXRSys Steam Frame client. Add THIS script to Steam as a non-Steam game
# (Proton off) so SteamVR's OpenXR runtime is used. The client finds the OXRSys host by itself;
# extra arguments go to the client, e.g. --host <ip> to pin one host.
# A log is written to ~/oxrsys-frame.log for troubleshooting.
here=$(cd "$(dirname "$0")" && pwd)
exec "$here/oxrsys-frame" "$@" >"$HOME/oxrsys-frame.log" 2>&1
