#!/bin/sh
# Launcher for the OXRSys Steam Frame client. Add THIS script to Steam as a non-Steam game
# (Proton off) so SteamVR's OpenXR runtime is used. Extra arguments go to the client, e.g.
#   --host 10.86.200.234      (the Mac's address on the Frame's USB network link)
# A log is written to ~/oxrsys-frame.log for troubleshooting.
here=$(cd "$(dirname "$0")" && pwd)
exec "$here/oxrsys-frame" "$@" >"$HOME/oxrsys-frame.log" 2>&1
