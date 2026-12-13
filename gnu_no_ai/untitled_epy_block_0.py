import numpy as np
from gnuradio import gr
import zlib
from collections import deque

class blk(gr.basic_block):
    def __init__(self):
        gr.basic_block.__init__(self, name='Recover checked frames', in_sig=[np.uint8], out_sig=[np.uint8])
        self.marker = 0xd391d391
        self.shift = 0
        self.seen = 0
        self.state = 'search'
        self.bits = 0
        self.byte = 0
        self.frame = bytearray()
        self.length = 0
        self.pending = deque()

    def forecast(self, noutput_items, ninputs):
        return [1] * ninputs

    def general_work(self, input_items, output_items):
        inp, out = input_items[0], output_items[0]
        used = 0
        produced = 0
        while produced < len(out):
            if self.pending:
                out[produced] = self.pending.popleft()
                produced += 1
                continue
            if used == len(inp):
                break
            bit = int(inp[used]) & 1
            used += 1
            if self.state == 'search':
                self.shift = ((self.shift << 1) | bit) & 0xffffffff
                self.seen += 1
                if self.seen >= 32 and self.shift == self.marker:
                    self.state = 'frame'
                    self.frame.clear()
                    self.bits = self.byte = self.length = 0
                continue
            self.byte = (self.byte << 1) | bit
            self.bits += 1
            if self.bits != 8:
                continue
            self.frame.append(self.byte)
            self.bits = self.byte = 0
            if len(self.frame) == 2:
                self.length = int.from_bytes(self.frame, 'big')
                if not 1 <= self.length <= 4096:
                    self.state = 'search'
                    self.seen = self.shift = 0
            elif self.length and len(self.frame) == self.length + 6:
                data = self.frame[2:-4]
                if (zlib.crc32(data) & 0xffffffff) == int.from_bytes(self.frame[-4:], 'big'):
                    self.pending.extend(data)
                self.state = 'search'
                self.seen = self.shift = 0
        self.consume(0, used)
        return produced
