import pmt
import numpy as np
from gnuradio import gr

class blk(gr.sync_block):
    def __init__(self, samples_per_frame=65536):
        gr.sync_block.__init__(
            self,
            name='RF Air-Time Watchdog',
            in_sig=[np.complex64],
            out_sig=[np.complex64]
        )
        self.samples_per_frame = int(samples_per_frame)
        self.sample_counter = 0
        self.frames_sent_air = 0
        self.target_frames = 0
        self.completed = False

        self.message_port_register_in(pmt.intern("status"))
        self.set_msg_handler(pmt.intern("status"), self.handle_status)

    def handle_status(self, msg):
        self.target_frames = pmt.to_long(msg)
        self.completed = False

    def work(self, input_items, output_items):
        in0 = input_items[0]
        out = output_items[0]
        out[:] = in0

        n = len(in0)
        self.sample_counter += n

        while self.sample_counter >= self.samples_per_frame:
            self.sample_counter -= self.samples_per_frame
            self.frames_sent_air += 1

            if self.target_frames > 0 and not self.completed:
                if self.frames_sent_air >= self.target_frames:
                    self.completed = True
                    print(f"\n=======================================================")
                    print(f"[WATCHDOG] ALL {self.target_frames} FRAMES TRANSMITTED ON AIR!")
                    print(f"[WATCHDOG] Stopping flowgraph cleanly. Safe to stop SatDump!")
                    print(f"=======================================================\n")
                    return -1

        return n
