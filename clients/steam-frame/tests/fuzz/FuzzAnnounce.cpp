// SPDX-License-Identifier: MPL-2.0
// libFuzzer: server announce parsing.
#include <cstddef>
#include <cstdint>
#include <cstdlib>

#include "core/Messages.h"

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size)
{
    oxr::frame::ParsedAnnounce parsed;
    if (oxr::frame::ParseServerAnnounce(data, size, &parsed) == oxr::frame::AnnounceError::None)
    {
        if (parsed.serverName.size() > 64 || parsed.encodedWidth == 0 || parsed.encodedHeight == 0)
        {
            std::abort();
        }
    }
    return 0;
}
