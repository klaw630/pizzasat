import numpy as np
from gnuradio import gr

class blk(gr.sync_block):
    def __init__(self):
        gr.sync_block.__init__(
            self,
            name='Byte Gate (Auto GAP)',
            in_sig=[np.uint8],
            out_sig=[np.uint8]
        )
        self.buf = bytearray()

    def work(self, input_items, output_items):
        in0 = input_items[0]
        out = output_items[0]
        n = len(in0)
        
        # Ha az aktuális blokkban szerepel a 'GAP!' jelző (vagy csupa nulla), akkor vivőszünetet ad
        data_bytes = in0.tobytes()
        if b'GAP!' in data_bytes or data_bytes.count(0) > (n * 0.8):
            out[:] = 0
        else:
            out[:] = in0
        return n