// SPDX-License-Identifier: MPL-2.0
//
// oxrsys-frame: OXRSys streaming client for the Steam Frame.
//
//   oxrsys-frame [--host <ip-or-name>]... [--no-broadcast] [--no-audio] [--verbose]
//   OXRSYS_HOST=10.86.200.234,192.168.1.20 oxrsys-frame
//
// Launch it from Steam (non-Steam game, Proton off) so SteamVR's OpenXR runtime is used.

#include <csignal>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <string>
#include <vector>

#include "XrApp.h"
#include "core/Log.h"

namespace
{
oxr::frame::XrApp* g_app = nullptr;

void OnSignal(int)
{
    if (g_app)
    {
        g_app->RequestExit(); // async-signal-safe: sets an atomic flag
    }
}

void Usage()
{
    std::fprintf(stderr,
                 "usage: oxrsys-frame [--host <ip-or-name>]... [--no-broadcast] [--no-audio] [--verbose]\n"
                 "  --host          OXRSys host to contact directly (repeatable); also OXRSYS_HOST=a,b\n"
                 "  --no-broadcast  only use --host addresses, ignore discovery broadcasts\n"
                 "  --no-audio      do not request headset audio\n"
                 "  --verbose       debug logging\n");
}
} // namespace

int main(int argc, char** argv)
{
    oxr::frame::AppOptions options;
    if (const char* env = std::getenv("OXRSYS_HOST"))
    {
        std::stringstream list(env);
        std::string host;
        while (std::getline(list, host, ','))
        {
            if (!host.empty())
            {
                options.hosts.push_back(host);
            }
        }
    }
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        if (arg == "--host" && i + 1 < argc)
        {
            options.hosts.emplace_back(argv[++i]);
        }
        else if (arg == "--no-broadcast")
        {
            options.listenForBroadcasts = false;
        }
        else if (arg == "--no-audio")
        {
            options.audio = false;
        }
        else if (arg == "--verbose")
        {
            oxr::frame::SetMinLogLevel(oxr::frame::LogLevel::Debug);
        }
        else if (arg == "--help" || arg == "-h")
        {
            Usage();
            return 0;
        }
        else
        {
            std::fprintf(stderr, "unknown argument: %s\n", arg.c_str());
            Usage();
            return 2;
        }
    }
    if (!options.listenForBroadcasts && options.hosts.empty())
    {
        std::fprintf(stderr, "--no-broadcast needs at least one --host\n");
        return 2;
    }

    oxr::frame::XrApp app(options);
    g_app = &app;
    std::signal(SIGINT, OnSignal);
    std::signal(SIGTERM, OnSignal);
    std::signal(SIGPIPE, SIG_IGN);
    const int result = app.Run();
    g_app = nullptr;
    return result;
}
