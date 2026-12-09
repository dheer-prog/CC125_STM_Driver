# CC1125 driver

This folder contains the MCU-independent C++17 driver for the CC1125. The chip implements the RF modulation, demodulation and hardware packet engine; the driver configures those features and moves payload bytes through SPI.

The firmware application now uses the driver's synchronous serial mode for direct FX.25 streams. The packet/FIFO API described below remains available to other clients and host tests, but `App/radio_app.cpp` does not use packet events for FX.25. In synchronous serial mode, GPIO1 supplies the bit clock, GPIO2 supplies RX data, and GPIO0 is the TX data input. See the root README for board wiring and the SmartRF Studio compatibility limitation.

## Architecture and portability

```text
Application: chooses payloads, commands and link behavior
    calls Cc1125
        calls the RadioPort interface
            implemented by Stm32RadioPort
                calls STM32 HAL / GPIO / timers
                    accesses the CC1125
```

`RadioPort` is the hardware-access interface below the driver, not a generic radio API above it. The application creates a concrete port, then passes it into the driver:

```cpp
radio::Stm32RadioPort port(false); // Optional reset wire not connected
radio::Cc1125 chip(port);
```

The constructor stores a reference; it neither initializes hardware nor takes ownership of the port. The port must outlive the driver. The application is responsible for initializing the MCU peripherals before calling `begin()`.

| Change | What can remain | What must change or be checked |
|---|---|---|
| STM32 to another MCU, same CC1125 | `Cc1125`, register definitions and packet behavior | Implement `RadioPort` for the new MCU; integrate startup and event servicing |
| Different STM32 board, same CC1125 | Most driver and adapter logic | Pin mapping, peripheral selection, clocks, reset connection and RF profile |
| CC1125 to another radio IC | Potentially the SPI/GPIO/timer adapter | New chip driver, register map, command protocol and application integration; the adapter contract may need different ready/reset behavior |

Changing radio chips is not currently a drop-in substitution: the application directly uses the `Cc1125` API. A future generic packet-radio interface above chip drivers could hide those differences. This implementation does not yet provide one.

## Files

| File | Purpose |
|---|---|
| [Cc1125.hpp](Cc1125.hpp) | Public API, configuration/result types and private member declarations |
| [Cc1125.cpp](Cc1125.cpp) | SPI protocol, configuration, packet state machine, calibration and recovery |
| [RadioPort.hpp](RadioPort.hpp) | Abstract hardware services used by the driver |
| [Registers.hpp](Registers.hpp) | Named register addresses in `radio::reg`; no runtime behavior |
| [Profiles/UserProfile.hpp](Profiles/UserProfile.hpp) | Configuration pairs imported from the user's SmartRF HTML export |
| `Profiles/Studio1k2.hpp`, `Profiles/Studio50k.hpp` | Additional TI reference profiles |

The concrete STM32 implementation lives in [../Platform/Stm32/](../Platform/Stm32/). Payload creation and serial logging live in [../App/radio_app.cpp](../App/radio_app.cpp), not in this driver. See the [project README](../README.md) for wiring, build instructions and console commands.

## RadioPort interface

These virtual functions must be implemented by an MCU adapter or a simulated port for tests. The interface itself contains no data members.

| Function | Contract |
|---|---|
| `select(active)` | Assert CSn when true and release it when false |
| `ready()` | Return true when the CC1125 SO signal is low after CSn assertion |
| `transfer(tx, rx, size, timeoutMs)` | Synchronously exchange SPI bytes; return false on failure; do not change CSn |
| `resetPin(asserted)` | Assert/release optional hardware reset; may do nothing if unwired |
| `hasResetPin()` | Tell the driver whether hardware reset is available |
| `millis()` | Return a wrapping 32-bit millisecond counter for deadlines |
| `delayUs(us)` | Wait for the requested microsecond interval |
| `hasTemperatureAdc()` | Optional capability flag; defaults to false for adapters without an ADC connection |
| `readTemperatureMillivolts(out)` | Optional synchronous ADC sampling with CSn HIGH and no SPI; returns AnalogResult::Ok, Unsupported or Failed; restores MCU MISO configuration even on failure |
| Virtual destructor | Supports correct destruction through the base interface |

The driver controls transaction framing and CS timing. The adapter handles MCU-specific peripheral access. Driver calls belong in the main loop or a single owning task, never in an ISR. There is no internal bus lock; applications sharing a bus or using an RTOS must serialize access.

## Configuration and result types

| Type | Members and meaning |
|---|---|
| `RegisterValue` | `address`: standard or extended register address; `value`: one register byte |
| `Profile` | `registers`/`count`: register pairs; `oscillatorHz`: radio reference frequency; `minFrequencyHz`/`maxFrequencyHz`: allowed board/profile tuning range; `rssiOffsetDb`: correction added to signed RSSI |
| `PacketConfig` | Packet engine settings, detailed below |
| `ModemConfig` | Requested `bitRate`, `deviationHz`, `bandwidthHz` for 2-GFSK |
| `ActualModemConfig` | The same three quantities after hardware register quantization |
| `Identity` | `part`: chip identifier (CC1125 is 0x58); `revision`: silicon revision |
| `PacketInfo` | `length`, `crcChecked`, `crcOk`, `rssiValid`, `rssiDbm`, and raw `lqi` for the returned packet |
| `Diagnostics` | `marcState`: hardware radio state; `txBytes`/`rxBytes`: FIFO byte counts |
| `Statistics` | Counts of `txPackets`, `rxPackets`, `crcErrors`, `timeouts`, `rxOverflows`, `txUnderflows`, `recoveries` |
| `Event` | `kind`: None, PacketReceived, Transmitted or Error; `error`: result/error code |
| `TemperatureCalibration` | `referenceCelsius`, `referenceMillivolts`, `millivoltsPerCelsius`: voltage-to-temperature calibration; `calibrated`: caller's indicator that measured calibration replaces typical values |
| `TemperatureReading` | `celsius`, measured `millivolts`, and `calibrated` indicator; only updated on success |

`PacketConfig` fields:

| Member | Meaning |
|---|---|
| `lengthMode` | Fixed or Variable; variable mode prepends one length byte |
| `maxPayload` | Maximum allowed payload, or exact payload length in fixed mode; 1..120 |
| `preambleBytes` | Whole-byte preamble length: 1, 2, 3, 4, 5, 6, 7, 8, 12, 24 or 30 |
| `preamblePattern` | 0=AA, 1=55, 2=33, 3=CC |
| `syncWord` | Sync word bits; shorter sync configurations use the corresponding low bytes |
| `syncBytes` | 2, 3 or 4 bytes |
| `crc` | Disabled, Crc16Ibm or Crc16Ccitt |
| `whitening` | Enable/disable hardware data whitening |
| `addressMode` | 0=off, 1=exact, 2=also accept 00 broadcast, 3=also accept 00/FF broadcasts |
| `address` | Local receive-filter address; it is not automatically inserted into transmitted payloads |
| `rearmAfterRead` | Start another receive window after a successful `readPacket()`, using the previous timeout |

The type defaults to four preamble bytes. The example application explicitly selects three to match the supplied SmartRF settings. If addressing is enabled, the caller supplies the address as payload byte 0, and it counts toward payload length.

## Public functions

### Initialization and configuration

| Function | Behavior |
|---|---|
| `Cc1125(port)` | Bind to the hardware adapter; no hardware access yet |
| `begin()` | Calls `reset()` |
| `reset()` | Reset the radio, check chip identity, clear configuration/packet/event state; reapply profile and packet configuration afterwards |
| `readIdentity(out)` | Read part and revision registers |
| `applyProfile(profile)` | Reset to known defaults, write profile values and snapshot configuration registers for later restoration; invalidates packet configuration |
| `configurePacket(config)` | Program framing, FIFO mode, status appending, GPIO2 events and one-packet IDLE behavior; disable automatic calibration for the manual workaround |
| `configureModem(requested, actual)` | Encode supported 2-GFSK rate/deviation/bandwidth values and return quantized values; preserve profile-specific IF/AGC/analog tuning |
| `setFrequencyHz(requested, actual)` | Validate profile range, calculate frequency registers using the current supported band divider, clear frequency offset and calibrate |
| `setTxPower(ramp)` | Set the raw 0..63 PA ramp field; the argument is not dBm |
| `calibrate()` | Perform bounded, two-pass VCO calibration and retain the result with the higher capacitor index |

Configuration normally requires software IDLE, no unread packet and no pending event. Changing band matching, clock hardware or major modem settings may require a different profile, not just a setter.

### Packet operations and servicing

| Function | Behavior |
|---|---|
| `startTransmit(payload, length, timeoutMs)` | Validate, flush, calibrate, load the TX FIFO and issue STX; then return while RF transmission proceeds |
| `transmitBlocking(...)` | Start TX and repeatedly service it until completion/error; consumes the resulting event |
| `startReceive(timeoutMs)` | Flush, calibrate and issue SRX; receive completion is handled by `process()` |
| `process()` | Poll hardware state/FIFO counts, detect completion/errors/deadlines, read complete RX packets, and publish an event |
| `getEvent()` | Return and clear the single pending event; this is not an event queue |
| `readPacket(destination, capacity, info)` | Copy the buffered payload and metadata to the caller; insufficient capacity returns BufferTooSmall and retains the packet for retry |
| `stopReceive()` | Cancel only when currently receiving; otherwise returns Busy |
| `cancel()` | Abort an operation, flush buffers, discard pending packet/event and return to IDLE when successful |
| `idle()` | Alias for `cancel()` |

Timeouts must be 1..0x7FFFFFFF milliseconds. Radio-operation deadlines are measured after preparation/calibration; SPI readiness and calibration have their own bounded waits. The API is cooperative, not completely nonblocking: FIFO loading, register access, calibration and recovery use synchronous calls.

### Power, diagnostics and advanced access

| Function | Behavior |
|---|---|
| `sleep()` | Enter sleep from an available, configured IDLE state |
| `wake()` | Wake through SPI, wait for IDLE and restore cached configuration |
| `recover()` | Flush/restore a valid profile; try reset and restoration if needed; discard pending packet/event; leave IDLE on success, Fault on failure |
| `getState()` | Return software state, not the raw MARCSTATE register |
| `getStatistics()` | Return a const reference to counters; they persist across radio resets for the lifetime of the driver object |
| `readRssi(out)` | Read live RSSI and apply profile correction; return InvalidRssi when not valid |
| `readTemperatureCelsius(out, calibration)` | Synchronous measurement in configured IDLE only; enable the analog path, ask the port for voltage, restore/verify registers, convert to Celsius; defaults to uncalibrated typical values |
| `readDiagnostics(out)` | Read MARC state and FIFO counts |
| `readRegister(address, out)` | Read one standard/extended register; blocked during sleep because CS would wake the chip |
| `writeRegister(address, value)` | Raw diagnostic write; invalidate managed profile/packet configuration |
| `strobe(command)` | Raw command access; invalidate configuration and mark software state Fault because managed state tracking no longer applies |
| `startFifoFaultTest(fault, timeoutMs)` | Deliberately underfill TX or stop draining continuous RX; enabled only with CC1125_ENABLE_FAULT_TESTS=1, otherwise Unsupported |
| `errorName(error)` | Free function returning a readable error label for logs |

After raw mutations, reset/reapply the profile and packet settings before normal operations. TX completion confirms local transmission, not peer reception. ACKs/retries belong to the application/link layer.

## Private member variables

| Member | Purpose |
|---|---|
| `MaxPayload` | Public compile-time payload limit of 120 bytes |
| `CacheSize` | 105 entries: 47 standard registers plus 58 extended configuration registers |
| `port_` | Non-owning reference to the concrete hardware adapter |
| `state_` | Uninitialized, Idle, Receiving, Transmitting, Sleeping or Fault |
| `profileValid_` | A usable RF profile has been applied |
| `packetValid_` | Managed packet settings have been applied |
| `packetPending_` | A received payload is waiting for the application to read it |
| `faultRx_` | Diagnostic RX overflow test is active; normal FIFO draining is suppressed |
| `temperatureMode_` | Analog GPIO1 mode may be active; temporarily bypass SO-ready polling for write-only restoration while known awake; retained after failed restoration until reset succeeds |
| `started_` | Millisecond timestamp of the current operation |
| `timeout_` | Its timeout interval; also reused for receive rearming |
| `profile_` | Profile metadata, including oscillator/range/RSSI correction; caller register pointer/count are cleared after loading |
| `packet_` | Last successfully applied packet configuration |
| `packetInfo_` | Metadata for the currently buffered receive packet |
| `received_` | Fixed 120-byte RAM buffer for one received payload |
| `cache_` | Configuration values used for restoration after wake/error |
| `cached_` | Per-entry flags indicating which cache values are available |
| `event_` | One pending completion/error notification |
| `statistics_` | Lifetime software counters |

There is no driver TX software queue and no dynamic payload allocation. In packet mode, the TX payload is copied into the radio FIFO before `startTransmit()` returns. The synchronous serial API instead clocks caller-provided bits through the GPIO interface; its input buffer must remain valid until the application reports serial TX completion. RX packet mode holds one unread packet. Profile register values are copied/snapshotted, so the caller need not retain the original profile array after successful loading.

## Private helper functions

| Function | Purpose |
|---|---|
| `transaction()` | Encode normal/extended/FIFO SPI access; exchange bytes with CS held low |
| `command()` | Issue one command strobe; handle the reset readiness wait |
| `selectReady()` | Assert CSn and wait for SO-low readiness with a timeout |
| `deselect()` | Apply end-of-transaction timing and release CSn |
| `put()` | Write a register and optionally update its cached value |
| `modify()` | Read-modify-write selected register bits, preserving others |
| `waitIdle()` | Poll MARCSTATE until IDLE, error or deadline |
| `forceIdle()` | Issue SIDLE and use error-state FIFO flush strobes if necessary |
| `flush()` | Reach IDLE and flush both RX and TX FIFOs |
| `restore()` | Write available cached configuration back to the chip |
| `calibrateHardware()` | Execute the two-pass calibration procedure without public API state checks |
| `configurationAllowed()` | Check state, unread packet and event restrictions before configuration |
| `operationAllowed()` | Apply those restrictions and additionally require valid profile/packet settings |
| `fail()` | Count the operation error, attempt recovery, publish the original error or RecoveryFailed |
| `configFailure()` | Mark partially failed configuration invalid and enter Fault |
| `cacheIndex()` | Map a supported configuration address to an array index; return -1 otherwise |

## Packetization and data flow

The application creates or acquires payload data. The driver has no sensor acquisition logic and does not invent an application message header.

For a 19-byte variable-length packet:

```text
Application payload:  00 01 ... 12
startTransmit():      adds length 13 and writes 13 00 01 ... 12 to TX FIFO
CC1125 hardware:      emits preamble | sync | 13 | payload | CRC
```

`configurePacket()` sets the rules; `startTransmit()` prepares FIFO bytes; the chip generates preamble, sync and CRC. Fixed-length mode has no length byte in the FIFO/on-air payload framing.

On reception:

```text
CC1125 hardware: receives frame, checks CRC, appends local RSSI/LQI status
process():      reads RX FIFO over SPI, validates length/status
                copies payload into received_, fills packetInfo_
                sets packetPending_ and PacketReceived event
readPacket():   copies payload/metadata into application-owned storage
Application:    logs, processes, stores or forwards the data
```

The two appended RX status bytes are local metadata, not the transmitted CRC bytes. `readPacket()` does not initiate reception or read the hardware FIFO again. `process()` already performed that transfer.

## Typical lifecycle and limits

### Temperature API

```cpp
radio::TemperatureReading result;
const auto error = chip.readTemperatureCelsius(result);
if (error == radio::Error::Ok) {
    // result.celsius is an uncalibrated estimate; result.millivolts is measured voltage.
}
```

For calibration, record the measured sensor voltage at a known temperature. Supply a `TemperatureCalibration` with that reference pair, a slope in mV/C, and `calibrated=true`. A second measured point gives slope `(V2-V1)/(T2-T1)`. The conversion is `T = referenceCelsius + (V-referenceMillivolts)/millivoltsPerCelsius`. Defaults are TI's typical values at 3 V radio supply; they are not a per-device calibration. Keep calibration and measurement supply conditions consistent.

No ADC service was made mandatory: older ports still compile and return Unsupported for temperature. The STM32 adapter uses PA1/ADC1_IN1, wired to the radio GPIO1/SO net. In direct serial mode this net carries the bit clock and PA1 is an EXTI input; while idle it is temporarily switched to analog input for temperature sampling. PB14 is SPI MISO on the same shared signal. The MCU does not drive either pin onto the radio output.

The driver saves all four modified registers, keeps temporary writes out of its configuration cache, and reads them back after restoration. It returns Busy during sleep, TX/RX or pending packet/event ownership. ADC failure returns Adc after restoration. Non-finite/out-of-range measurements return InvalidTemperature. Restoration failure returns RecoveryFailed and invalidates managed operation until reinitialization. A successful read leaves the radio in IDLE without generating a packet event. Temperature measurement is not part of packet acquisition and does not run automatically.

Host tests cover typical/calibrated/negative temperatures, invalid calibration, ADC failure, unsupported ports, setup-write failures, register restoration, operation conflicts, restoration failure/reset recovery, and subsequent packet transmission. Actual analog accuracy still requires board measurements.

1. Initialize the platform peripherals, then call `begin()` and check its result.
2. Call `applyProfile()` and `configurePacket()`, checking both results.
3. Call `startTransmit()` or `startReceive()` with a finite deadline.
4. Call `process()` regularly from the main loop and consume `getEvent()`.
5. For PacketReceived, call `readPacket()`; for Error, inspect its code and software state before restarting.

The STM32 example uses EXTI as a service hint and also polls periodically, so a missed edge need not stall an operation. No SPI or packet copying is done inside EXTI. The host tests replace the MCU adapter with a simulated `RadioPort` and exercise the same driver.

Managed RX finishes a packet in IDLE and rearms only when requested (or after reading with `rearmAfterRead`). There is a receive gap between packets. This version is intended for bounded packets, not lossless streaming. Long-packet FIFO servicing, wake-on-radio, direct serial data modes, generic multi-chip radio APIs, DMA and reliable-link protocols are not implemented here.
