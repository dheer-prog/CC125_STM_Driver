#pragma once

#include <cstddef>
#include <cstdint>

namespace frame::fx25 {

// FX.25 Tag 0x07 selects shortened RS(96,64): 64 data + 32 parity bytes.
constexpr size_t DataBytes = 64;
constexpr size_t ParityBytes = 32;
constexpr size_t TagBytes = 8;
constexpr size_t BlockBytes = TagBytes + DataBytes + ParityBytes;
constexpr size_t PreambleFlags = 4;
constexpr size_t PostambleFlags = 2;
constexpr size_t EncodedBytes = PreambleFlags + BlockBytes + PostambleFlags;
constexpr size_t MaxAx25Bytes = 51; // 14 addr + control/PID + 33 info + 2 FCS.

// Finds the FX.25 correlation tag in an asynchronous serial bit stream and
// returns the following tag+RS codeword block (without the surrounding flags).
class StreamDecoder {
public:
    void reset();
    bool pushBit(bool bit, uint8_t block[BlockBytes]);
    uint32_t tagMatches() const { return tagMatches_; }
private:
    uint64_t window_{0};
    size_t seen_{0};
    size_t codeBits_{0};
    bool collecting_{false};
    uint32_t tagMatches_{0};
    uint8_t block_[BlockBytes]{};
};

bool encode(const uint8_t* ax25, size_t ax25Size,
            uint8_t* output, size_t outputCapacity, size_t& outputSize);
bool decode(const uint8_t* input, size_t inputSize,
            uint8_t* ax25, size_t ax25Capacity, size_t& ax25Size);

} // namespace frame::fx25
