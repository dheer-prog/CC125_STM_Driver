#!/usr/bin/env python3
"""FX.25-64 text TX and payload-to-.bin RX for GNU Radio and Pluto SDR.

This implements the repository's Tag 0x07 + shortened RS(96,64) wire format.
It deliberately does not use gr-satellites' satellite-specific deframers: FX.25
tag search, RS correction and AX.25 UI/FCS extraction are performed here.

Sub-commands
  encode / decode   codec only, no GNU Radio needed
  selftest          full TX->simulated channel->RX DSP chain, no hardware
  tx / rx           Pluto SDR transmit / receive

The receive DSP chain (also used by the RTL-SDR script) is:
  channel filter + decimate -> FM demod -> low-pass -> midrange DC removal
  -> software symbol-timing PLL + differential NRZI decode -> BitReceiver
"""
import argparse
import math
import sys
import threading
import time
from pathlib import Path

try:
    import numpy
except ImportError:  # The codec-only encode/decode commands need no NumPy.
    numpy = None

TAG = bytes.fromhex("0ec009bccdb9b71e")  # Tag 0x07, each octet sent LSB first
FLAG = 0x7E
DATA_N, PARITY_N = 64, 32
MAX_INFO = 33

TAG_MAX_ERRORS = 15     # FX.25 tag correlation threshold used by the firmware
TARGET_SPS = 40         # samples/symbol after decimation in the RX chain
MIDRANGE_TAU = 0.3      # seconds: how fast the level tracker forgets old extremes
MIDRANGE_CLIP = 6.0     # FM-noise clicks beyond +/-6 deviations (24 kHz) are ignored
MIDRANGE_WIDE = 1.5     # a half-range above this is noise, not signal: forget it fast
MIDRANGE_FAST_TAU = 0.03  # seconds
STEADY_THRESHOLD = 0.4  # |change| between consecutive soft symbols below this = NRZI "1"
SCHMITT = 0.1           # hysteresis (in demod units) for edge detection
TIMING_GAIN = 0.25      # fraction of each edge's phase error corrected immediately
LPF_CUTOFF_BAUD = 0.75  # post-demod low-pass cutoff, in multiples of the baud rate
LPF_TRANS_BAUD = 0.5    # ... and its transition width
MIDRANGE_TAU = 0.3      # seconds: how fast the level tracker forgets old extremes
MIDRANGE_CLIP = 6.0     # FM-noise clicks beyond +/-6 deviations (24 kHz) are ignored
MIDRANGE_WIDE = 1.5     # a half-range above this is noise, not signal: forget it fast
MIDRANGE_FAST_TAU = 0.03  # seconds
STEADY_THRESHOLD = 0.7  # |change| between consecutive soft symbols below this = NRZI "1"
LPF_CUTOFF_BAUD = 0.75  # post-demod low-pass cutoff, in multiples of the baud rate
LPF_TRANS_BAUD = 0.5    # ... and its transition width

TAG_BITS = 0            # TAG as the integer the 64-bit receive window is compared to
for _b in TAG:
    for _i in range(8):
        TAG_BITS = (TAG_BITS << 1) | ((_b >> _i) & 1)


class GF256:
    def __init__(self):
        self.exp, self.log = [0] * 510, [0] * 256
        x = 1
        for i in range(255):
            self.exp[i], self.log[x] = x, i
            x <<= 1
            if x & 0x100:
                x ^= 0x11D
        for i in range(255, 510):
            self.exp[i] = self.exp[i - 255]

    def mul(self, a, b):
        return 0 if not a or not b else self.exp[self.log[a] + self.log[b]]

    def div(self, a, b):
        if not a:
            return 0
        if not b:
            raise ValueError("division by zero in RS decoder")
        return self.exp[(self.log[a] - self.log[b]) % 255]

    def alpha(self, n):
        return self.exp[n % 255]

    def power(self, a, n):
        return 1 if n == 0 else (0 if not a else self.alpha(self.log[a] * n))


GF = GF256()


def rs_generator():
    c = [1]
    for r in range(1, PARITY_N + 1):
        nxt = [0] * (len(c) + 1)
        for i, value in enumerate(c):
            nxt[i] ^= value
            nxt[i + 1] ^= GF.mul(value, GF.alpha(r))
        c = nxt
    return c


GEN = rs_generator()


def rs_encode(data):
    work = list(data) + [0] * PARITY_N
    for i in range(DATA_N):
        factor = work[i]
        if factor:
            for j, coeff in enumerate(GEN):
                work[i + j] ^= GF.mul(coeff, factor)
    return bytes(data) + bytes(work[DATA_N:])


def poly_eval(c, degree, x):
    value = c[degree]
    while degree:
        degree -= 1
        value = GF.mul(value, x) ^ c[degree]
    return value


def rs_decode(code):
    cword = list(code)
    synd = []
    for i in range(PARITY_N):
        root, value = GF.alpha(i + 1), 0
        for b in cword:
            value = GF.mul(value, root) ^ b
        synd.append(value)
    if not any(synd):
        return bytes(cword)

    locator, prev = [1] + [0] * PARITY_N, [1] + [0] * PARITY_N
    degree, shift, last = 0, 1, 1
    for n in range(PARITY_N):
        discrepancy = synd[n]
        for i in range(1, degree + 1):
            discrepancy ^= GF.mul(locator[i], synd[n - i])
        if discrepancy == 0:
            shift += 1
            continue
        saved = locator[:]
        scale = GF.div(discrepancy, last)
        for i in range(PARITY_N + 1 - shift):
            locator[i + shift] ^= GF.mul(scale, prev[i])
        if 2 * degree <= n:
            degree, prev, last, shift = n + 1 - degree, saved, discrepancy, 1
        else:
            shift += 1
    if degree == 0 or degree > PARITY_N // 2:
        raise ValueError("uncorrectable RS codeword")

    positions = []
    for pos in range(DATA_N + PARITY_N):
        power = DATA_N + PARITY_N - 1 - pos
        if poly_eval(locator, degree, GF.alpha(-power)) == 0:
            positions.append(pos)
    if len(positions) != degree:
        raise ValueError("uncorrectable RS codeword")

    omega = [0] * PARITY_N
    for i in range(PARITY_N):
        for j in range(min(degree, i) + 1):
            omega[i] ^= GF.mul(locator[j], synd[i - j])
    for pos in positions:
        power = DATA_N + PARITY_N - 1 - pos
        z = GF.alpha(-power)
        derivative = 0
        for j in range(1, degree + 1, 2):
            derivative ^= GF.mul(locator[j], GF.power(z, j - 1))
        if not derivative:
            raise ValueError("invalid RS error locator")
        cword[pos] ^= GF.div(poly_eval(omega, PARITY_N - 1, z), derivative)
    for i in range(PARITY_N):
        root, value = GF.alpha(i + 1), 0
        for b in cword:
            value = GF.mul(value, root) ^ b
        if value:
            raise ValueError("RS correction failed")
    return bytes(cword)


def crc_x25(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8408 if crc & 1 else 0)
    return (~crc) & 0xFFFF


def _append_flag(bits):
    bits.extend(bool((FLAG >> i) & 1) for i in range(8))


def _address(call, ssid, last):
    call = call.upper()
    if not 1 <= len(call) <= 6 or not call.isalnum() or not call.isascii() or not 0 <= ssid <= 15:
        raise ValueError("callsign must be 1..6 ASCII letters/digits and SSID 0..15")
    chars = call.ljust(6)
    return bytes([ord(c) << 1 for c in chars] + [0x60 | (ssid << 1) | int(last)])


def encode(payload, source="NOCALL", source_ssid=0,
           destination="NOCALL", destination_ssid=0):
    """Convert UTF-8 application bytes into the 110-byte raw FX.25 frame."""
    payload = bytes(payload)
    if not 1 <= len(payload) <= MAX_INFO:
        raise ValueError("payload must encode to 1..33 bytes")
    ax = (_address(destination, destination_ssid, False) +
          _address(source, source_ssid, True) + b"\x03\xf0" + payload)
    ax += crc_x25(ax).to_bytes(2, "little")
    bits = []
    _append_flag(bits)
    ones = 0
    # AX.25 bytes go LSB-first; FCS octets are bit-reversed for FX.25.
    for b in ax[:-2]:
        for i in range(8):
            bit = (b >> i) & 1
            bits.append(bool(bit))
            ones = ones + 1 if bit else 0
            if ones == 5:
                bits.append(False)
                ones = 0
    for b in ax[-2:]:
        for i in range(8):
            bit = (b >> (7 - i)) & 1
            bits.append(bool(bit))
            ones = ones + 1 if bit else 0
            if ones == 5:
                bits.append(False)
                ones = 0
    _append_flag(bits)
    pad_bit = 0
    while len(bits) < DATA_N * 8:
        bits.append(bool((FLAG >> pad_bit) & 1))
        pad_bit = (pad_bit + 1) % 8
    data = bytearray(DATA_N)
    for i, bit in enumerate(bits[:DATA_N * 8]):
        data[i // 8] |= int(bit) << (i % 8)
    # Tag on wire is little-endian representation; four leading and two trailing flags.
    return bytes([FLAG] * 4) + TAG + rs_encode(data) + bytes([FLAG] * 2)


def _unpack_ax25(data):
    bits = [(data[i // 8] >> (i % 8)) & 1 for i in range(DATA_N * 8)]
    if bits[:8] != [(FLAG >> i) & 1 for i in range(8)]:
        raise ValueError("FX.25 data block has no opening flag")
    flag = [(FLAG >> i) & 1 for i in range(8)]
    end = next((i for i in range(8, len(bits) - 7) if bits[i:i + 8] == flag), None)
    if end is None:
        raise ValueError("FX.25 data block has no closing flag")
    body, ones = [], 0
    for bit in bits[8:end]:
        if ones == 5:
            if bit:
                raise ValueError("invalid AX.25 bit stuffing")
            ones = 0
            continue
        body.append(bit)
        ones = ones + 1 if bit else 0
    if not body or len(body) % 8:
        raise ValueError("AX.25 body is not byte aligned")
    raw = bytearray(len(body) // 8)
    for i, bit in enumerate(body):
        raw[i // 8] |= bit << (i % 8)
    # Reverse the bit order back in the two FCS octets.
    for i in range(len(raw) - 2, len(raw)):
        raw[i] = int(f"{raw[i]:08b}"[::-1], 2)
    if len(raw) < 18 or raw[14:16] != b"\x03\xf0":
        raise ValueError("not an AX.25 UI frame")
    if int.from_bytes(raw[-2:], "little") != crc_x25(raw[:-2]):
        raise ValueError("AX.25 FCS check failed")
    return bytes(raw[16:-2]), bytes(raw)


def decode(frame):
    """Decode either a raw 110-byte frame or a tag+RS 104-byte block."""
    frame = bytes(frame)
    if len(frame) == 110:
        frame = frame[4:-2]
    if len(frame) != 104:
        raise ValueError("expected a 110-byte FX.25 frame or 104-byte tag+RS block")
    if sum((a ^ b).bit_count() for a, b in zip(frame[:8], TAG)) > TAG_MAX_ERRORS:
        raise ValueError("FX.25 correlation tag mismatch")
    code = rs_decode(frame[8:])
    return _unpack_ax25(code[:DATA_N])


class BitReceiver:
    """Hunt Tag 0x07 in LSB-first, already-demodulated NRZ bits."""
    def __init__(self, output):
        self.out = output
        self.window, self.seen = 0, 0
        self.collect = None
        self.bit_count = 0
        self.tags = 0
        self.blocks = 0
        self.bad_blocks = 0
        self.payloads = 0

    def push(self, bit):
        self.window = ((self.window << 1) | int(bool(bit))) & ((1 << 64) - 1)
        self.seen = min(64, self.seen + 1)
        if self.collect is None:
            if self.seen == 64 and (self.window ^ TAG_BITS).bit_count() <= TAG_MAX_ERRORS:
                self.collect, self.bit_count = bytearray(TAG), 0
                self.tags += 1
            return
        n = self.bit_count
        if n % 8 == 0:
            self.collect.append(0)
        if bit:
            self.collect[-1] |= 1 << (n % 8)
        self.bit_count += 1
        if self.bit_count == (DATA_N + PARITY_N) * 8:
            block = bytes(self.collect)
            self.collect = None
            self.window, self.seen = 0, 0      # restart the tag hunt after the block
            self.blocks += 1
            try:
                payload, _ = decode(block)
                self.out.write(len(payload).to_bytes(2, "little") + payload)
                self.out.flush()
                self.payloads += 1
                print("received", payload.hex(), repr(payload.decode("utf-8", "replace")),
                      file=sys.stderr)
            except ValueError as exc:
                self.bad_blocks += 1
                print("discarded FX.25 block:", exc, file=sys.stderr)


# --------------------------------------------------------------------------
# Modulation helpers
# --------------------------------------------------------------------------
def nrzi_symbols(octets, level=0):
    """LSB-first NRZI: a 0 bit toggles the line level, a 1 bit holds it."""
    symbols = []
    for octet in octets:
        for i in range(8):
            if not (octet >> i) & 1:
                level ^= 1
            symbols.append(level)
    return symbols, level


def tx_burst(frame, preamble_bytes=48, gap_symbols=200):
    """Symbols for one transmission: preamble + FX.25 frame + idle tail.

    The preamble is 0x00 bytes, which NRZI turns into a level that toggles on
    every symbol. That gives the receiver's DC blocker and clock recovery the
    maximum number of transitions to lock to. The idle tail keeps the radio
    transmitting long enough for the last IIO buffer to be flushed.
    """
    pre, level = nrzi_symbols(bytes(preamble_bytes))
    body, level = nrzi_symbols(frame, level)
    return pre + body + [level] * gap_symbols


def _tx_sps(args):
    ratio = args.sample_rate / args.baud
    sps = int(round(ratio))
    if sps < 4 or abs(ratio - sps) > 1e-6:
        raise ValueError("sample rate must be an integer multiple (>= 4) of the baud rate")
    return sps


def _modulator(digital, args):
    return digital.gfsk_mod(samples_per_symbol=_tx_sps(args),
                            sensitivity=2.0 * math.pi * args.deviation / args.sample_rate,
                            bt=0.5, verbose=False, log=False, do_unpack=False)


# --------------------------------------------------------------------------
# Receive DSP chain (shared with the RTL-SDR script)
# --------------------------------------------------------------------------
def _make_nrzi_sink(gr, receiver, sps):
    half = sps / 2.0

    class NrziSink(gr.sync_block):
        """Symbol timing recovery + differential NRZI decoder.

        Input is the centred FM-demodulated signal at `sps` samples/symbol.
        Timing: a small digital PLL. A Schmitt trigger finds the level changes
        (symbol boundaries); each one pulls the symbol phase toward 0, and the
        signal is sampled when the phase passes mid-symbol. Long steady runs
        have no edges, so the phase simply free-runs (radio clocks are within
        ~100 ppm, i.e. a few hundredths of a symbol per frame).
        Decoding: NRZI only needs to know whether the level CHANGED between two
        symbols (change = 0 bit, no change = 1 bit). Comparing neighbouring soft
        values cancels any residual DC bias and makes polarity irrelevant.
        FSK levels are about +/-1; STEADY_THRESHOLD sits between "same" and
        "changed" (the alternating-bit eye of GFSK BT=0.5 is only ~0.7 tall).
        """
        def __init__(self):
            gr.sync_block.__init__(self, name="FX.25 timing + NRZI decoder",
                                   in_sig=[numpy.float32], out_sig=None)
            self.phase = 0.0
            self.state = 0
            self.last = None
            self.bits = 0

        def work(self, input_items, output_items):
            x = input_items[0]
            phase, state, last = self.phase, self.state, self.last
            for v in x.tolist():
                before = phase
                phase += 1.0
                new = 1 if v > SCHMITT else (-1 if v < -SCHMITT else state)
                if new != state:
                    if state:
                        phase -= TIMING_GAIN * (phase if phase < half else phase - sps)
                    state = new
                if phase >= sps:
                    phase -= sps
                    before -= sps
                if before < half <= phase:
                    if last is not None:
                        receiver.push(int(abs(v - last) < STEADY_THRESHOLD))
                        self.bits += 1
                    last = v
            self.phase, self.state, self.last = phase, state, last
            return len(x)
    return NrziSink()


def _make_midrange(gr, sub, tau_samples, fast_tau_samples):
    class Midrange(gr.sync_block):
        """Subtracts the midpoint of the signal's recent extremes, (max + min) / 2.

        Unlike a mean-based DC blocker this stays centred through the 0x7E pad
        bytes at the end of the FX.25 block, which are 7:1 unbalanced after NRZI:
        the extremes learned from the preamble and data are kept for ~tau, so the
        long unbalanced stretch cannot drag the centre away. Extremes are
        learned instantly (attack) and forgotten slowly (decay).
        """
        def __init__(self):
            gr.sync_block.__init__(self, name="midrange DC remover",
                                   in_sig=[numpy.float32], out_sig=[numpy.float32])
            self.hi = self.lo = None

        def work(self, input_items, output_items):
            x, out = input_items[0], output_items[0]
            for start in range(0, len(x), sub):
                blk = x[start:start + sub]
                clipped = numpy.clip(blk, -MIDRANGE_CLIP, MIDRANGE_CLIP)
                bh, bl = float(clipped.max()), float(clipped.min())
                if self.hi is None:
                    self.hi, self.lo = bh, bl
                else:
                    wide = 0.5 * (self.hi - self.lo) > MIDRANGE_WIDE
                    a = 1.0 - math.exp(-len(blk) / (fast_tau_samples if wide else tau_samples))
                    self.hi = bh if bh > self.hi else self.hi + (bh - self.hi) * a
                    self.lo = bl if bl < self.lo else self.lo + (bl - self.lo) * a
                out[start:start + len(blk)] = blk - 0.5 * (self.hi + self.lo)
            return len(x)
    return Midrange()


def _make_meter(gr, deviation):
    class Meter(gr.sync_block):
        """Reports signal level and the carrier offset seen by the FM demodulator."""
        def __init__(self):
            gr.sync_block.__init__(self, name="signal meter",
                                   in_sig=[numpy.complex64, numpy.float32], out_sig=None)
            self.lock = threading.Lock()
            self.power, self.fm, self.count = 0.0, 0.0, 0

        def work(self, input_items, output_items):
            iq, fm = input_items[0], input_items[1]
            power = float(numpy.sum(iq.real ** 2 + iq.imag ** 2))
            total = float(numpy.sum(fm))
            with self.lock:
                self.power += power
                self.fm += total
                self.count += len(fm)
            return len(fm)

        def snapshot(self):
            with self.lock:
                n, power, fm = self.count, self.power, self.fm
                self.power, self.fm, self.count = 0.0, 0.0, 0
            if not n:
                return None
            return 10.0 * math.log10(power / n + 1e-20), fm / n * deviation
    return Meter()


def attach_receiver(flow, source, args, receiver):
    """Connect source -> demod chain -> BitReceiver inside top_block `flow`.

    `source` must produce complex baseband at args.sample_rate, tuned to
    (nominal frequency - args.lo_offset). Returns (nrzi_sink, meter); the caller
    must keep references to both so Python does not garbage-collect them.
    """
    from gnuradio import gr, analog
    from gnuradio import filter as grfilter
    from gnuradio.filter import firdes

    decim = int(args.sample_rate // (args.baud * TARGET_SPS))
    if decim < 1:
        raise ValueError("sample rate is too low for this baud rate")
    rate2 = args.sample_rate / decim
    sps2 = rate2 / args.baud
    if args.channel_cutoff >= rate2 / 2.0:
        raise ValueError(f"--channel-cutoff must be below {rate2 / 2.0:.0f} Hz")

    shift = args.lo_offset + args.freq_offset
    chan_taps = firdes.low_pass(1.0, args.sample_rate, args.channel_cutoff,
                                args.channel_cutoff * 0.5)
    xlate = grfilter.freq_xlating_fir_filter_ccf(decim, chan_taps, shift, args.sample_rate)
    quad = analog.quadrature_demod_cf(rate2 / (2.0 * math.pi * args.deviation))
    smooth = grfilter.fir_filter_fff(
        1, firdes.low_pass(1.0, rate2, args.baud * LPF_CUTOFF_BAUD, args.baud * LPF_TRANS_BAUD))
    # Removes the carrier-frequency error so the clock recovery (which makes sign
    # decisions around 0) sees symmetric levels.
    dc = _make_midrange(gr, max(1, int(round(8 * sps2))), MIDRANGE_TAU * rate2, MIDRANGE_FAST_TAU * rate2)
    nrzi = _make_nrzi_sink(gr, receiver, sps2)
    meter = _make_meter(gr, args.deviation)

    flow.connect(source, xlate, quad, smooth, dc, nrzi)
    flow.connect((xlate, 0), (meter, 0))
    flow.connect((quad, 0), (meter, 1))
    flow.keepalive = (nrzi, meter, dc)
    return nrzi, meter


def run_receiver(args, make_source, description):
    """Run a live receive flowgraph until Ctrl-C, printing a status line each second.

    make_source() is called once inside the flowgraph and must return the
    complex source block (and may adjust args.sample_rate to the real rate).
    """
    from gnuradio import gr
    output = open(args.output, "wb", buffering=0)
    receiver = BitReceiver(output)

    class Flow(gr.top_block):
        def __init__(self):
            gr.top_block.__init__(self, "FX.25-64 receiver")
            source = make_source()
            self.nrzi, self.meter = attach_receiver(self, source, args, receiver)

    try:
        flow = Flow()
    except RuntimeError as exc:
        output.close()
        raise RuntimeError(f"Could not open the radio: {exc}") from exc
    print(f"{description}: {args.frequency:.0f} Hz, {args.baud:.0f} baud, "
          f"deviation {args.deviation:.0f} Hz, sample rate {args.sample_rate:.0f}; "
          f"payloads -> {args.output}", file=sys.stderr)
    print("Ctrl-C to stop. 'fm-dc' is the carrier offset in kHz; if it is large, "
          "pass it back as --freq-offset (Hz).", file=sys.stderr)
    flow.start()
    try:
        while True:
            time.sleep(1.0)
            snap = flow.meter.snapshot()
            level = (f"level={snap[0]:6.1f} dBFS fm-dc={snap[1] / 1000.0:+6.2f} kHz"
                     if snap else "no samples")
            print(f"{level} bits={flow.nrzi.bits} tags={receiver.tags} "
                  f"blocks={receiver.blocks} bad={receiver.bad_blocks} "
                  f"payloads={receiver.payloads} file-bytes={output.tell()}",
                  file=sys.stderr)
    except KeyboardInterrupt:
        pass
    finally:
        flow.stop()
        flow.wait()
        output.close()


# --------------------------------------------------------------------------
# Pluto SDR modes and the no-hardware self test
# --------------------------------------------------------------------------
def run_tx(args):
    try:
        from gnuradio import gr, blocks, digital, iio
    except ImportError as exc:
        raise RuntimeError("GNU Radio with gr-iio Python bindings is required for Pluto SDR mode") from exc
    payload = bytes.fromhex(args.payload) if args.payload_hex else args.payload.encode("utf-8")
    frame = encode(payload, args.source, args.source_ssid,
                   args.destination, args.destination_ssid)
    burst = tx_burst(frame, args.preamble, args.gap)
    forever = args.count == 0
    symbols = burst if forever else burst * args.count

    class Flow(gr.top_block):
        def __init__(self):
            gr.top_block.__init__(self, "FX.25-64 Pluto TX")
            src = blocks.vector_source_b(symbols, forever)
            mod = _modulator(digital, args)
            sink = iio.fmcomms2_sink_fc32(
                args.uri, [True, True, False, False], 32768, False)
            sink.set_samplerate(int(args.sample_rate))
            sink.set_frequency(int(args.frequency))
            sink.set_bandwidth(int(args.bandwidth))
            sink.set_attenuation(0, args.attenuation)
            sink.set_filter_params("Auto", "", 0, 0)
            self.connect(src, mod, sink)

    flow = Flow()
    seconds = len(symbols) / args.baud
    print(f"Pluto TX: {len(frame)}-byte FX.25 frame, "
          f"{'repeating until Ctrl-C' if forever else f'{args.count} bursts'} "
          f"({len(burst) / args.baud:.2f} s each), {args.frequency:.0f} Hz, "
          f"{args.baud:.0f} baud", file=sys.stderr)
    flow.start()
    if forever:
        try:
            while True:
                time.sleep(0.5)
        except KeyboardInterrupt:
            flow.stop()
            flow.wait()
    else:
        flow.wait()
        time.sleep(1.0)     # let the last IIO buffers drain before the process exits
        print(f"Pluto TX flow completed ({seconds:.1f} s of symbols)", file=sys.stderr)


def run_rx(args):
    try:
        from gnuradio import iio
    except ImportError as exc:
        raise RuntimeError("GNU Radio with gr-iio Python bindings is required for Pluto SDR mode") from exc

    def make_source():
        src = iio.fmcomms2_source_fc32(args.uri, [True, True, False, False], 32768)
        src.set_samplerate(int(args.sample_rate))
        src.set_frequency(int(args.frequency - args.lo_offset))
        src.set_gain_mode(0, "slow_attack")
        src.set_gain(0, args.rx_gain)
        src.set_filter_params("Auto", "", 0, 0)
        return src
    run_receiver(args, make_source, "Pluto RX")


def run_selftest(args):
    """TX symbols -> GFSK -> frequency offset + noise -> the real RX chain."""
    try:
        from gnuradio import gr, blocks, analog, digital
    except ImportError as exc:
        raise RuntimeError("GNU Radio Python bindings are required for selftest") from exc
    import io
    payload = bytes.fromhex(args.payload) if args.payload_hex else args.payload.encode("utf-8")
    frame = encode(payload, args.source, args.source_ssid,
                   args.destination, args.destination_ssid)
    count = max(1, args.count)
    lead = int(args.sim_lead * args.baud)           # noise-only symbols before the signal
    symbols = [0] * lead + tx_burst(frame, args.preamble, args.gap) * count
    sps = _tx_sps(args)
    sink_file = io.BytesIO()
    receiver = BitReceiver(sink_file)

    class Flow(gr.top_block):
        def __init__(self):
            gr.top_block.__init__(self, "FX.25-64 simulated channel")
            src = blocks.vector_source_b(symbols, False)
            mod = _modulator(digital, args)
            osc = analog.sig_source_c(args.sample_rate, analog.GR_COS_WAVE,
                                      args.lo_offset + args.sim_offset, 1.0, 0.0)
            mix = blocks.multiply_cc()
            noise = analog.noise_source_c(analog.GR_GAUSSIAN, args.sim_noise, 1)
            add = blocks.add_cc()
            # gate: signal off for the lead-in, on afterwards
            gate = blocks.stream_mux(gr.sizeof_float, [max(1, lead * sps), 1000000000])
            g0 = blocks.vector_source_f([0.0], True)
            g1 = blocks.vector_source_f([1.0], True)
            g2c = blocks.float_to_complex()
            gmul = blocks.multiply_cc()
            self.connect(g0, (gate, 0))
            self.connect(g1, (gate, 1))
            self.connect(gate, g2c)
            self.connect(src, mod, (gmul, 0))
            self.connect(g2c, (gmul, 1))
            self.connect(gmul, (mix, 0))
            self.connect(osc, (mix, 1))
            self.connect(mix, (add, 0))
            self.connect(noise, (add, 1))
            self.nrzi, self.meter = attach_receiver(self, add, args, receiver)

    flow = Flow()
    flow.start()
    flow.wait()
    data, got = sink_file.getvalue(), 0
    while len(data) >= 2:
        n = int.from_bytes(data[:2], "little")
        got += data[2:2 + n] == payload
        data = data[2 + n:]
    print(f"selftest: carrier offset {args.sim_offset:+.0f} Hz, noise {args.sim_noise}: "
          f"tags={receiver.tags} blocks={receiver.blocks} bad={receiver.bad_blocks} "
          f"decoded {got}/{count} frames -> {'PASS' if got == count else 'FAIL'}")
    return 0 if got == count else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    enc = sub.add_parser("encode", help="encode text as a raw 110-byte FX.25 frame")
    enc.add_argument("payload")
    enc.add_argument("-o", "--output", type=Path)
    dec = sub.add_parser("decode", help="decode raw FX.25 frame bytes")
    dec.add_argument("input", type=Path)
    for mode in ("tx", "rx", "selftest"):
        p = sub.add_parser(mode)
        p.add_argument("--uri", default="ip:192.168.2.1", help="Pluto IIO URI")
        p.add_argument("--frequency", type=float, default=869225000)
        p.add_argument("--sample-rate", type=float, default=960000)
        p.add_argument("--baud", type=float, default=1200)
        p.add_argument("--deviation", type=float, default=4000)
        p.add_argument("--bandwidth", type=float, default=200000, help="Pluto analog bandwidth")
        p.add_argument("--output", type=Path, default=Path("received.bin"),
                       help="RX payload records: uint16 little-endian length + payload")
        p.add_argument("--rx-gain", type=float, default=40)
        p.add_argument("--attenuation", type=float, default=40,
                       help="Pluto TX attenuation in dB (higher = weaker)")
        p.add_argument("--lo-offset", type=float, default=100000,
                       help="tune the receiver this many Hz below the signal to dodge the DC spike")
        p.add_argument("--freq-offset", type=float, default=0,
                       help="measured carrier error in Hz (see 'fm-dc' in the RX status line)")
        p.add_argument("--channel-cutoff", type=float, default=20000,
                       help="receiver channel filter cutoff in Hz; must exceed carrier error + ~4 kHz")
        if mode in ("tx", "selftest"):
            p.add_argument("payload", nargs="?" if mode == "selftest" else None,
                           default="hello", help="UTF-8 string, 1..33 bytes")
            p.add_argument("--payload-hex", action="store_true",
                           help="interpret payload as hex bytes (example: 0ABC means bytes 0A BC)")
            p.add_argument("--source", default="NOCALL")
            p.add_argument("--source-ssid", type=int, default=0)
            p.add_argument("--destination", default="NOCALL")
            p.add_argument("--destination-ssid", type=int, default=0)
            p.add_argument("--preamble", type=int, default=48,
                           help="0x00 preamble bytes before each frame")
            p.add_argument("--gap", type=int, default=200, help="idle symbols after each frame")
            p.add_argument("--count", type=int, default=5,
                           help="number of bursts to send; 0 = repeat until Ctrl-C")
        if mode == "selftest":
            p.add_argument("--sim-offset", type=float, default=8000,
                           help="simulated carrier error in Hz")
            p.add_argument("--sim-noise", type=float, default=0.1,
                           help="simulated noise amplitude (signal amplitude is 1.0)")
            p.add_argument("--sim-lead", type=float, default=1.0,
                           help="seconds of noise-only input before the first burst")
    args = parser.parse_args()
    try:
        if args.command == "encode":
            raw = encode(args.payload.encode("utf-8"))
            args.output.write_bytes(raw) if args.output else print(raw.hex())
        elif args.command == "decode":
            payload, ax = decode(args.input.read_bytes())
            print("payload hex:", payload.hex())
            print("payload utf8:", payload.decode("utf-8", "replace"))
            print("AX.25:", ax.hex())
        elif args.command == "selftest":
            sys.exit(run_selftest(args))
        elif args.command == "tx":
            run_tx(args)
        else:
            run_rx(args)
    except (ValueError, OSError, RuntimeError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
