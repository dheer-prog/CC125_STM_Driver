#!/usr/bin/env python3
"""Decode an FX.25 frame from the NRZI-decoded hex printed by ``rx_raw``."""

from fx25_paste import decode_capture


# Paste the hex digits from one or more ``RAW RX ... HEX=...`` console lines.
# Keep only the hex digits; ``bytes.fromhex`` accepts spaces and newlines.
hex_val = """
0D6B18AE6B78B5ED4C06343CC3769E6B1B92280ACF753ECF750DCFB63D57B40DC3732DCE627B9EE19A3CC33A3CDB3530E7F53CD7359CC3353CDB39BC66603887736006EAB9B67578AE6B78AEDBF30CE7F01CB6E7190EC0B9AE21D9AEE1B9AEF339AC21A1ADD1F56CD1335C8B33A0C3B35DDB336CC3339CC9
"""


def main():
    try:
        captured_bytes = bytes.fromhex(hex_val)
        payload, _ax25_frame = decode_capture(captured_bytes)
    except ValueError as exc:
        raise SystemExit(f"FX.25 decode failed: {exc}") from exc

    # The payload is binary, so print its hex representation (not UTF-8 text).
    print(f"Payload length: {len(payload)} bytes")
    print(f"Payload hex: {payload.hex().upper()}")


if __name__ == "__main__":
    main()
