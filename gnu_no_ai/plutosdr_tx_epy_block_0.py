import numpy as np
from gnuradio import gr
import zlib

class blk(gr.sync_block):
    def __init__(self, filename='/home/dhher/satlab/hello.txt'):
        gr.sync_block.__init__(self, name='Repeat framed file', in_sig=None, out_sig=[np.uint8])
        with open(filename, 'rb') as f:
            data = f.read()
        if not data or len(data) > 4096:
            raise ValueError('Input file must contain 1 to 4096 bytes')
        frame = bytes([0x55] * 128) + bytes.fromhex('d391d391') + len(data).to_bytes(2, 'big') + data + (zlib.crc32(data) & 0xffffffff).to_bytes(4, 'big')
        self.frame = np.frombuffer(frame, dtype=np.uint8)
        self.pos = 0

    def work(self, input_items, output_items):
        out = output_items[0]
        indices = (np.arange(len(out)) + self.pos) % len(self.frame)
        out[:] = self.frame[indices]
        self.pos = (self.pos + len(out)) % len(self.frame)
        return len(out)
