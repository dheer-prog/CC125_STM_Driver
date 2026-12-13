# Pluto FX.25 test

This procedure sends FX.25-64 over RF with an ADALM-Pluto and receives/decodes it on the laptop with an RTL-SDR. The Pluto generates the FX.25 frame in software and transmits it as 2-GFSK. The RTL-SDR flowgraph demodulates the signal, hunts the FX.25 tag, corrects RS errors, checks the AX.25 FCS, and writes recovered payload records to a binary file.

## Hardware and software

- ADALM-Pluto connected to the laptop over USB or Ethernet.
- RTL-SDR connected to the same laptop for receive. The TX Pluto cannot simultaneously be the independent receiver in this test. A second Pluto may be used instead of the RTL-SDR, as described below.
- GNU Radio Python bindings, gr-iio for Pluto access, and gr-osmosdr with RTL-SDR support.
- Run these commands from the repository root. Confirm the Pluto URI; the examples use `ip:192.168.2.1`.

The firmware's default RF settings are about 869.225 MHz, 1200 baud, 2-GFSK, 4 kHz deviation, and 15.625 kHz RX bandwidth. Use the same carrier, baud, modulation, and deviation on both SDR flows. Use an appropriately shielded or attenuated setup and a frequency/power permitted for your location.

## 1. Check the codec without radios

Run the simulated GNU Radio channel first. Here `0ABC` is interpreted as two payload bytes, `0A BC`:

```sh
python3 tools/fx25_gnuradio.py selftest 0ABC --payload-hex --count 2
```

Expected result includes `decoded 2/2 frames -> PASS`. This checks encoding, modulation/demodulation, and decoding in the simulated channel; it does not check RF hardware.

You can also inspect the exact 110-byte FX.25 frame that will be sent:

```sh
python3 tools/fx25_paste.py encode --hex 0ABC
```

The output has a comment followed by 220 hex characters. The frame is four `7E` flags, the Tag 0x07 bytes, the 96-byte RS(96,64) codeword, and two trailing `7E` flags. The Pluto `tx` command performs this same encoding internally.

## 2. Start the laptop receiver

Plug in the RTL-SDR and start the receive flowgraph in Terminal 1:

```sh
python3 tools/fx25_rtlsdr.py \
  --frequency 869225000 \
  --sample-rate 960000 \
  --baud 1200 \
  --deviation 4000 \
  --gain 30 \
  --output received.bin
```

Leave it running. The status line reports signal level, detected tags, decoded blocks, rejected blocks, payload count, and output file size. Start RX before TX so it is already listening when the burst begins.

## 3. Transmit bytes with the Pluto

In Terminal 2, send five copies of the two-byte payload `0A BC`:

```sh
python3 tools/fx25_gnuradio.py tx 0ABC \
  --payload-hex \
  --uri ip:192.168.2.1 \
  --frequency 869225000 \
  --sample-rate 960000 \
  --baud 1200 \
  --deviation 4000 \
  --attenuation 40 \
  --count 5
```

The TX flow emits a software preamble and then each complete 110-byte FX.25 frame. `--count 0` repeats until Ctrl-C. If the receiver reports no tags, first check the Pluto URI, RF frequency, antenna/cabling, and receiver signal level. If the signal level is strong but decoding fails, reduce TX power/increase attenuation or adjust the receiver frequency using `--freq-offset` based on the displayed `fm-dc` measurement.

## 4. Stop RX and inspect the `.bin` file

After TX finishes, stop Terminal 1 with Ctrl-C. The file stores records as a 2-byte little-endian payload length followed by that many payload bytes. With `0ABC`, each correct record is `02 00 0A BC`.

Display the file bytes:

```sh
xxd -g1 received.bin
```

Or parse every record and print the payload hex:

```sh
python3 - <<'PY'
from pathlib import Path

data = Path("received.bin").read_bytes()
pos = 0
while pos < len(data):
    if pos + 2 > len(data):
        raise ValueError("truncated record length")
    size = int.from_bytes(data[pos:pos + 2], "little")
    pos += 2
    payload = data[pos:pos + size]
    if len(payload) != size:
        raise ValueError("truncated payload")
    pos += size
    print(payload.hex().upper())
PY
```

Expected output is `0ABC` once for each received frame. If you omit `--payload-hex` and transmit `"hello"`, the RX file contains the five UTF-8 bytes for `hello` instead.

## Using a second Pluto as the receiver

If you have two Plutos, run the RX flow on the receiving Pluto instead of using an RTL-SDR:

```sh
python3 tools/fx25_gnuradio.py rx \
  --uri ip:192.168.2.2 \
  --frequency 869225000 \
  --sample-rate 960000 \
  --baud 1200 \
  --deviation 4000 \
  --output received.bin
```

Replace `ip:192.168.2.2` with the receiving unit's actual URI. Start this command before running the Pluto TX command. The output record format and parsing instructions are the same.

## Pluto TX to STM32/BOOSTXL RX

In this direction, the Pluto sends FX.25 and the STM32 firmware on the NUCLEO-F411RE/BOOSTXL receives and deframes it. No RTL-SDR is needed.

1. Connect the BOOSTXL-CC1125 to the STM32 using the wiring in the repository README. Connect a suitable antenna or attenuated RF path between it and the Pluto.
2. Open the NUCLEO UART console at 115200 8N1. The app initializes the `user` profile at boot; if needed, enter `init` and wait for `OK`.
3. Start FX.25 receive on the STM32 before transmitting:

   ```text
   rx
   ```

4. In a terminal on the Pluto host, send two copies of binary payload `0A BC`:

   ```sh
   python3 tools/fx25_gnuradio.py tx 0ABC \
     --payload-hex \
     --uri ip:192.168.2.1 \
     --frequency 869225000 \
     --sample-rate 960000 \
     --baud 1200 \
     --deviation 4000 \
     --attenuation 40 \
     --count 2
   ```

5. The STM32 console should print `RX AX.25 payload len=2 HEX=0ABC` for each valid frame. Enter `status` to see received frame and FX.25 decode counters; enter `stop` to stop receiving.

The Pluto TX defaults match the firmware's nominal carrier and modulation. The CC1125 carrier is approximately 869224854 Hz, about 146 Hz below the Pluto command's 869225000 Hz default. If you change the carrier, rate, or deviation on either radio, update the other end to match.

## STM32/BOOSTXL TX to Pluto RX

In this direction, the STM32 firmware creates and transmits FX.25; a Pluto connected to the laptop receives and writes decoded payload records to `received.bin`. No RTL-SDR is needed.

1. Connect and power the STM32/BOOSTXL transmitter. Open its UART console at 115200 8N1. The app initializes the `user` profile at boot; if needed, enter `init` and wait for `OK`.
2. Start the Pluto receiver first in Terminal 1:

   ```sh
   python3 tools/fx25_gnuradio.py rx \
     --uri ip:192.168.2.1 \
     --frequency 869225000 \
     --sample-rate 960000 \
     --baud 1200 \
     --deviation 4000 \
     --output received.bin
   ```

3. On the STM32 UART console, transmit the two payload bytes `0A BC`:

   ```text
   tx 0ABC
   ```

   This `tx` command accepts application payload hex and adds AX.25 and FX.25 framing itself. Do not use `tx_raw` for this step.
4. The STM32 prints a local TX-complete message. In the Pluto receiver's status output, look for a detected tag and decoded payload. Send `tx 0ABC` again if you want additional records.
5. Stop Pluto RX with Ctrl-C, then inspect `received.bin` using the record parser in step 4 above. Each successful reception should decode to `0ABC`.

Use the RX flow's `--freq-offset` if the Pluto status reports a persistent carrier offset; the `fm-dc` value is printed in the receiver status line. The STM32 receiver diagnostics are available with `status`; its `rx` mode prints any rejected FX.25 blocks and continues listening.

## Troubleshooting checks

- `ModuleNotFoundError` for GNU Radio or IIO: the Python environment running the command needs GNU Radio and gr-iio. For RTL receive, it also needs gr-osmosdr with its RTL-SDR backend.
- Pluto connection error: verify USB/Ethernet connectivity and pass the correct `--uri`.
- `tags=0`: the receiver is not finding the FX.25 tag. Check that RF is present, frequency and baud match, and the selected channel filter covers the carrier offset.
- Tags increase but `bad` increases: the receiver is seeing something near the right format but the demodulated codeword or AX.25 FCS is invalid. Check deviation, modulation, RF level/clipping, and carrier offset.
- Valid frames but unexpected payload: confirm both TX and RX use the same `--payload-hex` interpretation and that the length-prefixed records are being parsed.

