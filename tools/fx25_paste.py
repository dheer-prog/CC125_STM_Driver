#!/usr/bin/env python3
"""Create/decode the exact 110-byte FX.25-64 stream used by this repository.

No GNU Radio is needed. Encode output can be pasted into the firmware's
``tx_raw`` UART command. For decode, pass the hex copied from ``rx_raw``.
"""
import argparse
import re
import sys
from pathlib import Path

import fx25_gnuradio as fx25


def read_hex(value):
    text = Path(value).read_text() if value != "-" else sys.stdin.read()
    # Accept either a plain hex string/file or the firmware's "RAW RX ...
    # HEX=..." lines. Join multiple RAW RX lines in their printed order.
    chunks = re.findall(r"\bHEX=([0-9a-fA-F]+)", text)
    if chunks:
        text = "".join(chunks)
    else:
        lines = [line.strip() for line in text.splitlines()
                 if re.fullmatch(r"\s*[0-9a-fA-F]+\s*", line)]
        text = "".join(lines) if lines else re.sub(r"\s+", "", text)
    if len(text) % 2 or not text or not re.fullmatch(r"[0-9a-fA-F]+", text):
        raise ValueError("input must contain an even number of hexadecimal digits")
    return bytes.fromhex(text)


def decode_capture(stream):
    """Find/decode a frame at any bit offset in a raw RX capture."""
    tag_bits = [((byte >> bit) & 1) for byte in fx25.TAG for bit in range(8)]
    bits = [((byte >> bit) & 1) for byte in stream for bit in range(8)]
    last = len(bits) - len(tag_bits) - (fx25.DATA_N + fx25.PARITY_N) * 8 + 1
    for start in range(max(0, last)):
        errors = sum(bits[start + i] != bit for i, bit in enumerate(tag_bits))
        if errors > fx25.TAG_MAX_ERRORS:
            continue
        first = start + len(tag_bits)
        code = bytearray(fx25.DATA_N + fx25.PARITY_N)
        for i, bit in enumerate(bits[first:first + len(code) * 8]):
            code[i // 8] |= bit << (i % 8)
        try:
            return fx25.decode(fx25.TAG + bytes(code))
        except ValueError:
            continue
    raise ValueError("no decodable Tag 0x07 FX.25 block found in capture")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    enc = sub.add_parser("encode", help="encode UTF-8 application text")
    enc.add_argument("payload")
    enc.add_argument("--hex", action="store_true", dest="payload_is_hex",
                     help="interpret payload as hex bytes (example: 0ABC means bytes 0A BC)")
    enc.add_argument("--source", default="NOCALL")
    enc.add_argument("--source-ssid", type=int, default=0)
    enc.add_argument("--destination", default="NOCALL")
    enc.add_argument("--destination-ssid", type=int, default=0)
    dec = sub.add_parser("decode", help="decode raw FX.25 hex from a file or stdin")
    dec.add_argument("input", help="hex file path, or - to read stdin")
    args = parser.parse_args()
    try:
        if args.command == "encode":
            payload = bytes.fromhex(args.payload) if args.payload_is_hex else args.payload.encode("utf-8")
            frame = fx25.encode(payload, args.source,
                                args.source_ssid, args.destination,
                                args.destination_ssid)
            print(f"# {len(frame)} bytes: flags + Tag 0x07 + RS(96,64) + flags")
            print(frame.hex().upper())
        else:
            payload, ax25 = decode_capture(read_hex(args.input))
            print("payload hex:", payload.hex().upper())
            print("payload UTF-8:", payload.decode("utf-8", "replace"))
            print("AX.25 hex:", ax25.hex().upper())
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
