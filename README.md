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

### Using the stream with SmartRF Studio

SmartRF Studio's **Packet TX / Packet RX screens cannot send or receive this exact stream by pasting hex**. Those screens use the CC1125 packet handler, which adds or expects packet synchronization and packet fields. This firmware instead uses synchronous serial mode and puts each FX.25 byte on the serial data pins. SmartRF Studio exposes register access and radio test functions; it does not provide a pasteable arbitrary synchronous-serial bitstream view. TI describes its supported test functions in the [SmartRF Studio Device Control Panel documentation](https://software-dl.ti.com/lprf/smartrftm_studio/docs/help/html/devicecontrol.html), and documents synchronous serial mode and GPIO timing in the [CC112x User's Guide, section 8.7.1](https://www.ti.com/lit/ug/swru295e/swru295e.pdf).

For a practical FX.25 test, use the script below to generate/decode bytes and use this STM32 firmware's `tx_raw` / `rx_raw` commands to put/capture the stream. SmartRF Studio can configure a second CC1125's RF parameters, but matching 2-GFSK settings alone does not make Packet TX/RX compatible. A SmartRF-controlled CC1125 can act as a synchronous-serial peer only with an external bitstream source/sink wired to its serial data and clock pins; configure synchronous serial mode, not Packet TX/RX. The external source must NRZI-encode outgoing bits, and the sink must capture and NRZI-decode them. Studio's Packet RX window will not display these raw bytes.

**Copy/paste workflow using this firmware:**

1. Build and flash this app onto the NUCLEO-F411RE connected to the BOOSTXL-CC1125. Use a second compatible radio as the peer. Match carrier, 1200 baud, 2-GFSK, approximately 4 kHz deviation, bandwidth, and NRZI convention.
2. Generate a complete 110-byte FX.25 stream:

   ```sh
   python3 tools/fx25_paste.py encode "hello" > /tmp/fx25.txt
   ```

   Copy only the 220-character hex line (not the comment).
3. Open the STM32 UART console at 115200 8N1. Enter `tx_raw ` followed by the hex line and press Enter. `tx_raw` sends exactly those bytes; it does not add FX.25 or AX.25 framing.
4. On the receiving firmware, enter `rx_raw` before transmission. It captures the most recent 2048 bytes in memory and prints them as `RAW RX ... HEX=...` when you enter `stop`, so UART logging does not interrupt reception. Start capture before transmission; raw mode has no tag hunt or framing to recover byte alignment if capture begins mid-stream.
5. Save the `RAW RX` lines to `capture.txt` and decode them:

   ```sh
   python3 tools/fx25_paste.py decode capture.txt
   ```

   The script joins the `HEX=` chunks, checks the tag and RS codeword, recovers the AX.25 UI frame, and validates its FCS.

**SmartRF Studio with an external serial host (advanced):**

1. Use a SmartRF-supported CC1125 evaluation setup that exposes the synchronous serial pins (TI documents TrxEB P7 pin 8/GPIO0 for serial data and P7 pin 4/GPIO2 for serial clock). A BOOSTXL-CC1125 plugged into the STM32 remains controlled by this firmware; SmartRF Studio cannot also own that radio over the same MCU connection.
2. In the Device Control Panel, select a matching 2-GFSK RF configuration: 869.225 MHz, 1200 symbols/s, about 4 kHz deviation and 15.625 kHz RX bandwidth. Apply the settings, then do not start Packet TX or Packet RX.
3. In Register View, stop/idle the radio and configure synchronous serial mode as described in CC112x User's Guide section 8.7.1: `PKT_CFG2.PKT_FORMAT=1`, clear `MDMCFG1.FIFO_EN` and `MDMCFG0.TRANSPARENT_MODE_EN`, set `SYNC_CFG0.SYNC_MODE=0`, and set `PREAMBLE_CFG1.NUM_PREAMBLE=0`. Set the serial clock and data GPIO functions for the direction you need. TX also requires `SERIAL_STATUS.IOC_SYNC_PINS_EN=1`; RX requires it clear. The register field names and values are device-specific; compare with `Cc1125::configureSynchronousSerial()`, `startSerialTransmit()`, and `startSerialReceive()` in this repository.
4. For TX, connect an external MCU/FPGA bit source to the serial data input and ground, issue `STX` from the Device Control Panel's RF Device Commands, and have the external host supply each generated stream bit in the CC1125's serial clock timing. For RX, set the radio to `SRX`, capture the serial data and clock pins with an external MCU/logic analyzer, and stop with `SIDLE`. Do not expect Packet RX to show the captured stream.
5. Transfer complete bytes between the external host and `fx25_paste.py`. The host must serialize each byte LSB-first and apply/reverse the same NRZI convention used by this firmware (`0` toggles, `1` holds). Then run the decode command on a complete 110-byte recovered FX.25 frame. SmartRF Studio controls the CC1125 and RF settings; the external host performs byte streaming and NRZI handling.

This is not a copy/paste operation inside SmartRF Studio. For a simple paste workflow, use the STM32 `tx_raw` / `rx_raw` commands described above. Exact connector availability varies by evaluation board; TI documents the [SmartRF serial-mode pin connections](https://software-dl.ti.com/lprf/smartrftm_studio/docs/help/html/devicecontrol.html) and [CC112x synchronous-serial timing](https://www.ti.com/lit/ug/swru295e/swru295e.pdf).

The FX.25 frame and FEC implementation follows the [FX.25 draft specification](https://eindhoven.space/wp-content/uploads/2022/12/fx-25_01_06.pdf). The CC1125 synchronous serial mode setup follows the [TI CC112x User's Guide, section 8.7.1](https://www.ti.com/lit/ug/swru295e/swru295e.pdf).

## GNU Radio test peer

`tools/fx25_paste.py` generates or decodes the exact bytes used by the firmware and needs only Python (no GNU Radio):

```sh
python3 tools/fx25_paste.py encode "hello"
python3 tools/fx25_paste.py decode capture.txt
```

`tools/fx25_gnuradio.py` also has codec-only commands, as well as GNU Radio TX/RX modes:

```sh
python3 tools/fx25_gnuradio.py encode "hello" -o frame.bin
python3 tools/fx25_gnuradio.py decode frame.bin
```

With GNU Radio and gr-iio installed, it sends and receives GFSK using an ADALM-Pluto:

```sh
python3 tools/fx25_gnuradio.py tx "hello" --uri ip:192.168.2.1
python3 tools/fx25_gnuradio.py rx --uri ip:192.168.2.1 --output received.bin
```

Defaults are 869.225 MHz, 1200 baud, 4 kHz deviation, 576 ksample/s, and `ip:192.168.2.1`. Set `--uri`, `--frequency`, `--sample-rate`, `--baud`, `--deviation`, `--bandwidth`, `--rx-gain`, and `--attenuation` for the Pluto and RF profile in use. This exchanges the raw FX.25 bitstream with NRZI plus GFSK; it does not add AX.25 over-the-air framing beyond the frame generated by the codec. Use RF settings that match the STM32/CC1125 and comply with local spectrum rules. RX writes length-prefixed payload records to the `.bin` output.

To monitor the Pluto transmission with an RTL-SDR, install GNU Radio, gr-osmosdr, and RTL-SDR support, then run this receive-only monitor in another terminal before transmitting:

```sh
python3 tools/fx25_rtlsdr_monitor.py --output rtl_received.bin
python3 tools/fx25_gnuradio.py tx "hello" --uri ip:192.168.2.1
```

The monitor uses the same FX.25-64 codec and writes recovered payloads to a length-prefixed binary file. RTL-SDR is receive-only; it is used here to check whether the Pluto signal can be demodulated and decoded independently of the CC1125 receiver. Its default 576 ksample/s rate matches the Pluto TX flow’s samples-per-symbol setting. Set `--frequency`, `--sample-rate`, `--baud`, `--deviation`, `--gain`, or `--ppm` to match the RF setup.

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
rx_raw
stop
pong
ping 10
burst 10
freq 869225000
modem 1200 4000 15625
power 38
temp
```

`tx` takes 1..33 bytes of contiguous hexadecimal application data and creates FX.25/AX.25 framing. `rx` receives FX.25 frames and prints the recovered AX.25 information field. `tx_raw` accepts 1..120 bytes of hex and transmits them without FX.25/AX.25 processing; `rx_raw` prints the NRZI-decoded serial stream as hex chunks without tag search, FEC, or frame validation. Raw RX begins byte packing when the command is entered, so start it before the signal and stop it after the bytes you want. `pong` listens and echoes valid FX.25 payloads. `ping N` sends numbered payloads and waits up to three seconds for an identical reply. `stop` returns the radio to IDLE. `status` reports direct serial TX/RX counts and rejected FX.25 blocks. TX completion confirms only that the local radio finished transmitting.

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
