#pragma once
#include "RadioPort.hpp"
#include "stm32f4xx_hal.h"

namespace radio {
// Board resources are initialized once by radio_board_init(), called after HAL/clock/UART init.
class Stm32RadioPort final : public RadioPort {
public:
    explicit Stm32RadioPort(bool resetConnected=false) : resetConnected_(resetConnected) {}
    void select(bool active) override;
    bool ready() const override;
    bool transfer(const uint8_t* tx,uint8_t* rx,size_t size,uint32_t timeoutMs) override;
    void resetPin(bool asserted) override;
    bool hasResetPin() const override { return resetConnected_; }
    uint32_t millis() const override { return HAL_GetTick(); }
    void delayUs(uint32_t us) override;
    bool hasTemperatureAdc() const override { return true; }
    AnalogResult readTemperatureMillivolts(float& millivolts) override;
private:
    bool resetConnected_;
};
}
extern "C" void radio_board_init(void);
extern "C" void radio_serial_begin_tx(const uint8_t* bytes, size_t length);
extern "C" bool radio_serial_tx_complete(void);
extern "C" void radio_serial_begin_rx(void);
extern "C" bool radio_serial_take_rx_bit(uint8_t* bit);
extern "C" void radio_serial_begin_clock_test(void);
extern "C" uint32_t radio_serial_clock_test_edges(void);
extern "C" void radio_serial_stop(void);
