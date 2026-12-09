# CC1125 / NUCLEO-F411RE FX.25 link

The STM32 app sends a complete FX.25-64 stream through the CC1125 synchronous serial interface. The CC1125 still performs RF modulation and demodulation, but its FIFO packet engine does not add a preamble, sync word, length byte, whitening, or radio CRC. FX.25 framing, tag search, Reed-Solomon correction, AX.25 FCS validation, and NRZI line coding are handled by firmware.

## Wiring

| STM32F411 pin | CC1125/BOOSTXL signal | Function |
|---|---|---|
| PB13 | SCLK | SPI2 clock |
| PB14 | SO | SPI MISO and chip-ready while SPI is used |
| PB15 | SI | SPI MOSI |
| PB12 | CSn | SPI chip select |
| PA1 | GPIO1/SO | CC1125 serial clock; EXTI1 captures both edges |
| PA0 | GPIO2 | CC1125 serial receive data, sampled on clock rising edge |
| PB0 | GPIO0 | STM32 serial transmit data into the CC1125 |
| GND | GND | Shared ground |
| PC7 | RESET_N, optional | Reset output, disabled by default in the adapter |

GPIO1/SO is a shared radio signal: PA1 and the SPI MISO PB14 must both remain inputs. Do not drive either pin. Add the PB0-to-GPIO0 and PA0-to-GPIO2 connections if they are not already present. Connector positions vary by BOOSTXL revision; verify the board schematic and use 3.3 V logic. Leave the BOOSTXL USB interface disconnected while the STM32 owns SPI and the GPIO signals.

PA1 is also used for the optional CC1125 temperature measurement while the radio is idle. During that operation the radio changes GPIO1's function and the adapter temporarily switches PA1 to ADC input, then restores the serial clock input.

## FX.25-64 stream

For each 1..33 byte application payload, the app builds an AX.25 UI frame (`control=0x03`, `PID=0xF0`, addresses, and CRC-16/X-25 FCS), bit-stuffs it, pads the 64-byte FX.25 data block with flag bits, and encodes Tag 0x07's shortened RS(96,64) code. Tag 0x07 corrects up to 16 erroneous byte symbols in a codeword. AX.25 FCS is checked after RS correction.

The emitted stream is:

```text
4 × 0x7E flags | 8-byte Tag 0x07 | 64 data bytes | 32 RS parity bytes | 2 × 0x7E flags
```

This is 110 bytes before NRZI line coding. All stream octets are serialized least-significant bit first; the AX.25 FCS is bit-reoriented as required by FX.25. The platform applies NRZI (`0` toggles the output level, `1` holds it) at the CC1125 clock edges. RX reverses NRZI, hunts the correlation tag with up to 15 bit errors, collects the fixed-size codeword, corrects it, then validates the AX.25 FCS.

The selected CC1125 profile is 1.2 kbit/s 2-GFSK, approximately 4 kHz deviation and 15.625 kHz RX bandwidth, around 869.225 MHz. Synchronous serial mode supports binary modulation formats such as 2-GFSK. Both radios must use matching carrier, rate, deviation, bandwidth, NRZI convention, and RF settings. The firmware uses blind serial mode and four preamble flags; CC1125 timing recovery is configured for under 2% symbol-rate offset.

**SmartRF Studio packet TX is not a direct FX.25 peer.** Packet mode adds its own sync/length handling and cannot emit the 64-bit FX.25 tag as this raw serial stream. Use a second FX.25-capable modem or matching firmware on another CC1125/STM32. SmartRF Studio is still useful for matching RF carrier/modulation settings and observing RF activity.

The FX.25 frame and FEC implementation follows the [FX.25 draft specification](https://eindhoven.space/wp-content/uploads/2022/12/fx-25_01_06.pdf). The CC1125 synchronous serial mode setup follows the [TI CC112x User's Guide, section 8.7.1](https://www.ti.com/lit/ug/swru295e/swru295e.pdf).

## UART console

Open the Nucleo ST-LINK virtual COM port on Linux at **115200 baud, 8 data bits, no parity, 1 stop bit, no flow control**. For example:

```sh
picocom -b 115200 /dev/ttyACM0
```

Commands are newline-terminated. Type `help` for the list. Common commands:

```text
status
tx 00010203040506070809
send19
rx
stop
pong
ping 10
burst 10
freq 869225000
modem 1200 4000 15625
power 38
temp
```

`tx` takes 1..33 bytes of contiguous hexadecimal application data. `rx` continuously receives FX.25 frames and prints the recovered AX.25 information field. `pong` listens and echoes valid payloads. `ping N` sends numbered payloads and waits up to three seconds for an identical reply. `stop` returns the radio to IDLE. `status` reports direct serial TX/RX counts and rejected FX.25 blocks. TX completion confirms only that the local radio finished transmitting.

## Driver and application split

| Location | Responsibility |
|---|---|
| `Radio/Cc1125.hpp/.cpp` | CC1125 register setup, SPI access, calibration, and synchronous serial mode control; FIFO packet APIs remain available to other callers |
| `Radio/RadioPort.hpp` | MCU-independent SPI, readiness, reset, and timing interface |
| `Platform/Stm32/Stm32RadioPort.cpp` | SPI2, GPIO setup, serial clock edge handling, NRZI TX, RX bit ring, and ADC sampling |
| `App/radio_app.cpp` | UART console, radio mode transitions, stream decoder, and application logging |
| `Frame/FrameBridge.cpp` | AX.25 address/FCS construction and validation |
| `Frame/Fx25Codec.cpp` | FX.25 Tag 0x07, RS(96,64), and streaming tag correlation |

The MCU-independent packet/FIFO driver APIs remain, but this app does not call `process()`, `startTransmit()`, or `readPacket()` for FX.25 traffic. The STM32 captures serial bits in EXTI and performs tag search/RS decoding in the main loop.

## Build

```sh
cmake --preset Debug
cmake --build --preset Debug
```

The firmware build checks the current code and emits `build/Debug/CC1125Driver.elf`. RF interoperability, pin routing, interrupt timing, and the CC1125 serial waveform still need confirmation on the physical boards.
