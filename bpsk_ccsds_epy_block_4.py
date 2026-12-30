import pmt
import numpy as np
from gnuradio import gr

class blk(gr.basic_block):
    def __init__(self):
        gr.basic_block.__init__(
            self,
            name='CCSDS Randomizer',
            in_sig=None,
            out_sig=None
        )
        self.message_port_register_in(pmt.intern("in"))
        self.message_port_register_out(pmt.intern("out"))
        self.set_msg_handler(pmt.intern("in"), self.handle_pdu)
        self.pn_seq = self._generate_ccsds_pn(2048)

    def _generate_ccsds_pn(self, num_bytes):
        # Szabványos CCSDS 8-bites LFSR: h(x) = x^8 + x^7 + x^5 + x^3 + 1, seed = 0xFF
        reg = 0xFF
        out = np.zeros(num_bytes, dtype=np.uint8)
        for b in range(num_bytes):
            byte_val = 0
            for bit in range(8):
                out_bit = reg & 1
                byte_val = (byte_val << 1) | out_bit
                # Visszacsatolás: x^8 + x^7 + x^5 + x^3 + 1
                fb = ((reg >> 0) ^ (reg >> 3) ^ (reg >> 5) ^ (reg >> 7)) & 1
                reg = (reg >> 1) | (fb << 7)
            out[b] = byte_val
        return out

    def handle_pdu(self, msg):
        meta = pmt.car(msg)
        vec = pmt.cdr(msg)
        data = np.array(pmt.u8vector_elements(vec), dtype=np.uint8)
        randomized = np.bitwise_xor(data, self.pn_seq[:len(data)])
        out_pdu = pmt.cons(meta, pmt.init_u8vector(len(randomized), randomized.tolist()))
        self.message_port_pub(pmt.intern("out"), out_pdu)
