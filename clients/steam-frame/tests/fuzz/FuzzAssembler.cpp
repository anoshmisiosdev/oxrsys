// SPDX-License-Identifier: MPL-2.0
// libFuzzer: Annex-B splitting of the raw input, then NAL units with fuzzed frame indices and
// codecs through the access-unit assembler.
#include <cstddef>
#include <cstdint>
#include <cstdlib>

#include "core/Bitstream.h"

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size)
{
    using namespace oxr::frame;
    for (StreamCodec codec : {StreamCodec::H265, StreamCodec::H264})
    {
        for (const NalInfo& nal : SplitAnnexB(data, size, codec))
        {
            if (nal.offset + nal.size > size)
            {
                std::abort();
            }
        }
    }
    AccessUnitAssembler assembler(
        [](AccessUnit&& unit) {
            if (unit.data.size() > 64 * 1024)
            {
                std::abort();
            }
        },
        64 * 1024);
    size_t offset = 0;
    while (offset + 4 <= size)
    {
        const uint32_t frame = data[offset];
        const StreamCodec codec = (data[offset + 1] & 1) ? StreamCodec::H264 : StreamCodec::H265;
        const bool keyframeFlag = (data[offset + 1] & 2) != 0;
        const size_t length = static_cast<size_t>(data[offset + 2]) |
                              (static_cast<size_t>(data[offset + 3] & 0x3f) << 8);
        offset += 4;
        const size_t take = length < size - offset ? length : size - offset;
        assembler.Push(data + offset, take, frame, frame, frame, codec, keyframeFlag);
        offset += take;
    }
    return 0;
}
