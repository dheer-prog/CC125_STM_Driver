#pragma once
#include "RadioPort.hpp"
#include <array>

namespace radio {
enum class Error : uint8_t {
    Ok, Busy, InvalidArgument, NotConfigured, WrongPart, Spi, Timeout,
    BufferTooSmall, NoPacket, Crc, MalformedPacket, RxOverflow, TxUnderflow,
    InvalidRssi, Unsupported, RecoveryFailed, Adc, InvalidTemperature
};
const char* errorName(Error error);
enum class State : uint8_t { Uninitialized, Idle, Receiving, Transmitting, Sleeping, Fault };
enum class EventKind : uint8_t { None, PacketReceived, Transmitted, Error };
struct Event { EventKind kind{EventKind::None}; Error error{Error::Ok}; };
struct RegisterValue { uint16_t address; uint8_t value; };
struct Profile {
    const RegisterValue* registers;
    size_t count;
    uint32_t oscillatorHz;
    uint32_t minFrequencyHz;
    uint32_t maxFrequencyHz;
    // Add to signed RSSI1. Zero if AGC_GAIN_ADJUST already includes calibration.
    int16_t rssiOffsetDb;
};
enum class LengthMode : uint8_t { Fixed, Variable };
enum class CrcMode : uint8_t { Disabled, Crc16Ibm, Crc16Ccitt };
struct PacketConfig {
    LengthMode lengthMode{LengthMode::Variable};
    uint8_t maxPayload{120}; // In fixed mode this is the exact length
    uint8_t preambleBytes{4};
    uint8_t preamblePattern{0}; // 0=AA, 1=55, 2=33, 3=CC
    uint32_t syncWord{0x930B51DE};
    uint8_t syncBytes{4}; // 2, 3, or 4
    CrcMode crc{CrcMode::Crc16Ibm};
    bool whitening{false};
    uint8_t addressMode{0}; // 0=off, 1=exact, 2=+00 broadcast, 3=+00/FF
    uint8_t address{0}; // RX filter only; TX address is caller's payload[0]
    bool rearmAfterRead{false};
};
struct ModemConfig { uint32_t bitRate; uint32_t deviationHz; uint32_t bandwidthHz; };
struct ActualModemConfig { double bitRate; double deviationHz; double bandwidthHz; };
struct Identity { uint8_t part{0}; uint8_t revision{0}; };
struct PacketInfo {
    size_t length{0};
    bool crcChecked{false};
    bool crcOk{false};
    bool rssiValid{false};
    int16_t rssiDbm{0};
    uint8_t lqi{0};
};
struct Diagnostics { uint8_t marcState{0}; uint8_t txBytes{0}; uint8_t rxBytes{0}; };
struct Statistics {
    uint32_t txPackets{0}, rxPackets{0}, crcErrors{0}, timeouts{0};
    uint32_t rxOverflows{0}, txUnderflows{0}, recoveries{0};
};
enum class FifoFault : uint8_t { TxUnderflow, RxOverflow };
struct TemperatureCalibration {
    // TI SWRA415D typical values at radio VDD=3 V; replace with measured
    // calibration for accuracy. Keep radio supply the same as during calibration.
    float referenceCelsius{25.0f};
    float referenceMillivolts{794.78f};
    float millivoltsPerCelsius{2.6733f};
    bool calibrated{false};
};
struct TemperatureReading {
    float celsius{0};
    float millivolts{0};
    bool calibrated{false};
};

class Cc1125 {
public:
    static constexpr size_t MaxPayload = 120;
    explicit Cc1125(RadioPort& port) : port_(port) {}
    Error begin();
    Error reset(); // Clears configuration; applyProfile/configurePacket again
    Error readIdentity(Identity& identity);
    Error applyProfile(const Profile& profile);
    Error configurePacket(const PacketConfig& config);
    // FX.25 direct bitstream mode: no CC1125 preamble/sync/length/FIFO framing.
    Error configureSynchronousSerial();
    Error startSerialTransmit();
    Error startSerialReceive();
    Error stopSerial();
    // Encodes 2-GFSK values; analog/AGC/IF settings remain profile-specific.
    Error configureModem(const ModemConfig& config, ActualModemConfig& actual);
    Error setFrequencyHz(uint32_t requested, uint32_t& actual);
    Error setTxPower(uint8_t paPowerRamp); // 0..63 raw field, not claimed dBm
    Error calibrate();
    Error startTransmit(const uint8_t* payload, size_t length, uint32_t timeoutMs);
    Error transmitBlocking(const uint8_t* payload, size_t length, uint32_t timeoutMs);
    Error startReceive(uint32_t timeoutMs); // Finite deadline required
    Error readPacket(uint8_t* destination, size_t capacity, PacketInfo& info);
    Error stopReceive();
    Error cancel();
    Error idle();
    Error sleep();
    Error wake();
    Error recover();
    void process();
    Event getEvent();
    State getState() const { return state_; }
    const Statistics& getStatistics() const { return statistics_; }
    Error readRssi(int16_t& dbm);
    // IDLE only, synchronous. Does not interrupt RX/TX or consume packet events.
    Error readTemperatureCelsius(TemperatureReading& reading,
                                 const TemperatureCalibration& calibration = {});
    Error readDiagnostics(Diagnostics& diagnostics);
    Error readRegister(uint16_t address, uint8_t& value);
    // Raw mutations invalidate managed configuration. Reapply profile afterwards.
    Error writeRegister(uint16_t address, uint8_t value);
    Error strobe(uint8_t command);
    // Available only when CC1125_ENABLE_FAULT_TESTS=1, otherwise Unsupported.
    Error startFifoFaultTest(FifoFault fault, uint32_t timeoutMs);
private:
    static constexpr size_t CacheSize = 47 + 58;
    RadioPort& port_;
    State state_{State::Uninitialized};
    bool profileValid_{false}, packetValid_{false}, packetPending_{false};
    bool serialMode_{false};
    bool faultRx_{false};
    bool temperatureMode_{false}; // SO cannot be trusted as digital ready in analog mode
    uint32_t started_{0}, timeout_{0};
    Profile profile_{};
    PacketConfig packet_{};
    PacketInfo packetInfo_{};
    std::array<uint8_t, MaxPayload> received_{};
    std::array<uint8_t, CacheSize> cache_{};
    std::array<bool, CacheSize> cached_{};
    Event event_{};
    Statistics statistics_{};
    Error transaction(uint16_t address, bool read, uint8_t* data, size_t length,
                      bool fifo = false);
    Error command(uint8_t command);
    Error commandWithoutReady(uint8_t command);
    Error selectReady();
    void deselect();
    Error put(uint16_t address, uint8_t value, bool remember = true);
    Error modify(uint16_t address, uint8_t mask, uint8_t value);
    Error waitIdle(uint32_t timeoutMs = 100);
    Error forceIdle();
    Error flush();
    Error restore();
    Error calibrateHardware();
    Error configurationAllowed() const;
    Error operationAllowed() const;
    Error fail(Error error);
    Error configFailure(Error error);
    static int cacheIndex(uint16_t address);
};
}
