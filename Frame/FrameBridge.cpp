#include "FrameBridge.hpp"
#include "Fx25Codec.hpp"

#include <cstring>

namespace frame {
namespace {
constexpr uint8_t ControlUi = 0x03;
constexpr uint8_t ProtocolNoLayer3 = 0xF0;
constexpr size_t FcsBytes = 2;
constexpr size_t Ax25HeaderBytes = offsetof(AX25, AX_payload);
constexpr size_t MaxAx25Bytes = Ax25HeaderBytes + MaxInfoPayload + FcsBytes;

// Change this default destination when you have assigned the peer's callsign.
// The SSID byte's low bit is clear because the source address follows it.
constexpr uint8_t DefaultDestination[7] = {
    uint8_t('N' << 1), uint8_t('O' << 1), uint8_t('C' << 1),
    uint8_t('A' << 1), uint8_t('L' << 1), uint8_t('L' << 1), 0x60
};

uint16_t calculateFcs(const uint8_t* bytes, size_t length) {
    // AX.25 uses CRC-16/X-25: reflected 0x8408, init FFFF, xorout FFFF.
    uint16_t fcs = 0xFFFF;
    for (size_t i = 0; i < length; ++i) {
        fcs ^= bytes[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            fcs = (fcs & 1u) ? uint16_t((fcs >> 1) ^ 0x8408u)
                             : uint16_t(fcs >> 1);
    }
    return uint16_t(~fcs);
}

bool validCallsignCharacter(char c) {
    return (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9');
}
} // namespace

// Default local/source address is installed again by set_addr() at app startup.
uint8_t AX_ADDR[7] = {
    uint8_t('N' << 1), uint8_t('O' << 1), uint8_t('C' << 1),
    uint8_t('A' << 1), uint8_t('L' << 1), uint8_t('L' << 1), 0x61
};

bool set_addr(const char* callsign, uint8_t ssid) {
    if (!callsign || ssid > 15) return false;
    const size_t length = std::strlen(callsign);
    if (length == 0 || length > 6) return false;
    for (size_t i = 0; i < length; ++i)
        if (!validCallsignCharacter(callsign[i])) return false;

    // AX.25 stores each uppercase callsign character shifted left one bit.
    for (size_t i = 0; i < 6; ++i) {
        const char c = i < length ? callsign[i] : ' ';
        AX_ADDR[i] = uint8_t(static_cast<uint8_t>(c) << 1);
    }
    // This is the source address and currently the final address (no digipeaters).
    AX_ADDR[6] = uint8_t(0x61u | (uint8_t(ssid << 1)));
    return true;
}

bool encode(const uint8_t* input, size_t inputSize,
            uint8_t* output, size_t outputCapacity, size_t& outputSize) {
    outputSize = 0;
    if ((!input && inputSize) || !output || inputSize == 0 ||
        inputSize > MaxInfoPayload)
        return false;

    uint8_t ax25[MaxAx25Bytes]{};
    // AX.25 address order is destination first, then source.
    std::memcpy(ax25, DefaultDestination, sizeof(DefaultDestination));
    std::memcpy(ax25 + sizeof(DefaultDestination), AX_ADDR, sizeof(AX_ADDR));
    ax25[14] = ControlUi;        // Change here if using another AX.25 frame type.
    ax25[15] = ProtocolNoLayer3; // Change here if using another protocol identifier.
    std::memcpy(ax25 + Ax25HeaderBytes, input, inputSize);

    const size_t coveredSize = Ax25HeaderBytes + inputSize;
    const uint16_t fcs = calculateFcs(ax25, coveredSize);
    ax25[coveredSize] = uint8_t(fcs & 0xFF); // AX.25 FCS is stored low byte first.
    ax25[coveredSize + 1] = uint8_t(fcs >> 8);
    return fx25::encode(ax25, coveredSize + FcsBytes, output, outputCapacity, outputSize);
}

bool decode(uint8_t* input, size_t inputSize, AX_payload& payload) {
    payload = {};
    if (!input) return false;

    uint8_t ax25[fx25::MaxAx25Bytes]{};
    size_t ax25Size = 0;
    if (!fx25::decode(input, inputSize, ax25, sizeof(ax25), ax25Size) ||
        ax25Size < Ax25HeaderBytes + FcsBytes ||
        ax25[14] != ControlUi || ax25[15] != ProtocolNoLayer3)
        return false;

    const size_t coveredSize = ax25Size - FcsBytes;
    const uint16_t expected = calculateFcs(ax25, coveredSize);
    const uint16_t received = uint16_t(ax25[coveredSize]) |
                              uint16_t(uint16_t(ax25[coveredSize + 1]) << 8);
    if (expected != received || ax25Size > inputSize) return false;

    // Keep the corrected AX.25 packet in the caller's buffer; offsetof() points
    // to the information field after FEC correction and FCS validation.
    std::memmove(input, ax25, ax25Size);
    payload.actual_bytes = input + offsetof(AX25, AX_payload);
    payload.cap = coveredSize - offsetof(AX25, AX_payload);
    return true;
}

} // namespace frame
