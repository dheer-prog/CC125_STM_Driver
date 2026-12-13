#!/usr/bin/env python3
"""Receive and decode this repo's FX.25-64 stream with an RTL-SDR.
wike fx25_gnuradio.py.

The demodulator chain lives in fx25_gnuradio.py (attach_receiver) so the
Pluto RX mode, this script and `fx25_gnuradio.py selftest` all share it.
"""
import argparse
from pathlib import Path

import fx25_gnuradio as fx25

# Sample-rate ranges the RTL2832U can actually run at (S/s).
RTL_RATE_RANGES = ((225001, 300000), (900001, 3200000))


def run(args):
    try:
        import gnuradio  # noqa: F401
    except ImportError as exc:
        raise RuntimeError("GNU Radio Python bindings are unavailable to this python3") from exc
    try:
        import osmosdr
    except ImportError as exc:
        raise RuntimeError("gr-osmosdr's osmosdr Python module is missing; "
                           "install gr-osmosdr with RTL-SDR support") from exc
    if not any(lo <= args.sample_rate <= hi for lo, hi in RTL_RATE_RANGES):
        raise ValueError("RTL-SDR only supports 225001-300000 and 900001-3200000 S/s; "
                         "try --sample-rate 960000")

    def make_source():
        source = osmosdr.source(args=f"numchan=1 rtl={args.rtl_index}")
        source.set_sample_rate(args.sample_rate)
        actual = source.get_sample_rate()
        if abs(actual - args.sample_rate) > 1:
            print(f"warning: RTL-SDR runs at {actual:.0f} S/s, not {args.sample_rate:.0f}; "
                  "using the real rate", flush=True)
            args.sample_rate = actual
        # Tune below the signal so the RTL's DC spike is outside the channel filter.
        source.set_center_freq(args.frequency - args.lo_offset, 0)
        source.set_freq_corr(args.ppm, 0)
        source.set_gain_mode(False, 0)          # manual gain, no AGC
        source.set_gain(args.gain, 0)
        return source

    fx25.run_receiver(args, make_source, "Listening on RTL-SDR")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--frequency", type=float, default=869225000)
    parser.add_argument("--sample-rate", type=float, default=960000,
                        help="must be 225001-300000 or 900001-3200000 for an RTL-SDR")
    parser.add_argument("--baud", type=float, default=1200)
    parser.add_argument("--deviation", type=float, default=4000)
    parser.add_argument("--gain", type=float, default=30,
                        help="tuner gain in dB; lower it if the Pluto is close by")
    parser.add_argument("--ppm", type=int, default=0, help="RTL-SDR frequency correction")
    parser.add_argument("--rtl-index", type=int, default=0,
                        help="RTL-SDR device index (default: first dongle, index 0)")
    parser.add_argument("--lo-offset", type=float, default=100000,
                        help="tune this many Hz below the signal to avoid the DC spike")
    parser.add_argument("--freq-offset", type=float, default=0,
                        help="measured carrier error in Hz (see 'fm-dc' in the status line)")
    parser.add_argument("--channel-cutoff", type=float, default=20000,
                        help="channel filter cutoff in Hz; must exceed carrier error + ~4 kHz")
    parser.add_argument("--output", type=Path, default=Path("rtl_received.bin"))
    args = parser.parse_args()
    try:
        if args.rtl_index < 0:
            raise ValueError("RTL-SDR index must be zero or greater")
        run(args)
    except (ValueError, OSError, RuntimeError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()