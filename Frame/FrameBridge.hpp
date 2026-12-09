#pragma once

#include <cstddef>
#include <cstdint>

namespace frame {

// A view of an AX.25 information field. decode() points this at the
// information bytes inside the received radio packet; cap is the byte count.
struct AX_payload {
    const uint8_t* actual_bytes{nullptr};
    size_t cap{0};
};

// Wire header followed by variable-length information bytes and a 2-byte FCS.
// Keep AX_payload as the final member: decode() uses offsetof() to find it.
struct AX25 {
    uint8_t destination[7];
    uint8_t source[7];
    uint8_t control;
    uint8_t pid;
    uint8_t AX_payload[1];
};

constexpr size_t MaxRadioPayload = 120;
// FX.25-64's 64-byte data block includes flags, bit stuffing and the AX.25 FCS.
// 33 bytes is the safe maximum with worst-case stuffing.
constexpr size_t MaxInfoPayload = 33;

// AX_ADDR is this node's configured source address in AX.25 shifted-byte form.
extern uint8_t AX_ADDR[7];

// Encode the AX.25 frame as a complete FX.25-64 over-the-air byte stream
// (flags, Tag 0x07, RS(96,64), postamble). Bytes are serialized LSB-first,
// then NRZI encoded by the radio platform adapter.
bool encode(const uint8_t* input, size_t inputSize,
            uint8_t* output, size_t outputCapacity, size_t& outputSize);

// Validate a recovered tag+RS block and return a view into input;
// input must outlive the view. The stream decoder strips flags and tag-searches.
bool decode(uint8_t* input, size_t inputSize, AX_payload& payload);

// Set the local/source callsign (1..6 uppercase letters/digits) and SSID 0..15.
bool set_addr(const char* callsign, uint8_t ssid);

} // namespace frame
