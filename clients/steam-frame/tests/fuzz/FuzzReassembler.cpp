// SPDX-License-Identifier: MPL-2.0
// libFuzzer: a sequence of datagrams (2-byte little-endian length prefix each) fed to the
// reassembler; every delivered NAL must stay within bounds.
#include <cstddef>
#include <cstdint>
#include <cstdlib>

#include "core/VideoReassembler.h"

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size)
{
    oxr::frame::VideoReassembler reassembler(
        [](const oxr::frame::ReassembledNal& nal) {
            if (nal.size > static_cast<size_t>(oxr::frame::VideoReassembler::kMaxPacketsPerUnit) * 1400u)
            {
                std::abort();
            }
            volatile uint8_t sink = 0;
            for (size_t i = 0; i < nal.size; i += 97)
            {
                sink = static_cast<uint8_t>(sink ^ nal.data[i]); // touch memory so ASan checks it
            }
        },
        [](const oxr::frame::ReceivedRenderPose&) {}, [](uint32_t, uint32_t, uint32_t) {});
    size_t offset = 0;
    int64_t now = 0;
    while (offset + 2 <= size)
    {
        const size_t length =
            static_cast<size_t>(data[offset]) | (static_cast<size_t>(data[offset + 1]) << 8);
        offset += 2;
        const size_t take = length < size - offset ? length : size - offset;
        reassembler.OnDatagram(data + offset, take, ++now);
        offset += take;
    }
    reassembler.Flush(now);
    reassembler.Reset();
    return 0;
}
