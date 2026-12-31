import os
import zlib
import pmt
import numpy as np
from gnuradio import gr

class blk(gr.basic_block):
    def __init__(self, target_path="C:/Users/Bazsi/Documents/live_output/kuldes", pre_frames=20, between_frames=4, repeat_count=1, parity_group=4, interleave_stride=16):
        gr.basic_block.__init__(
            self,
            name='CCSDS Universal File Transmitter',
            in_sig=None,
            out_sig=None
        )
        self.target_path = target_path
        self.pre_frames = pre_frames
        self.between_frames = between_frames
        self.repeat_count = max(1, int(repeat_count))
        self.parity_group = max(2, int(parity_group))
        self.interleave_stride = max(1, int(interleave_stride))
        self.message_port_register_in(pmt.intern("trig"))
        self.message_port_register_out(pmt.intern("out"))
        self.message_port_register_out(pmt.intern("watchdog"))
        self.set_msg_handler(pmt.intern("trig"), self.handle_trig)

        self.all_packets = []
        self.pkt_idx = 0
        self.notified_watchdog = False
        self._build_full_batch()

    def _build_full_batch(self):
        file_list = []
        if os.path.isdir(self.target_path):
            file_list = sorted([
                os.path.join(self.target_path, f)
                for f in os.listdir(self.target_path)
                if os.path.isfile(os.path.join(self.target_path, f))
            ])
        elif os.path.exists(self.target_path):
            file_list = [self.target_path]

        self.all_packets = []
        file_id = 1

        for f_idx, current_file in enumerate(file_list):
            fname = os.path.basename(current_file)
            with open(current_file, "rb") as f:
                raw = f.read()

            # Calculate CRC32 and pack 40-byte file header: 32B name + 4B size + 4B CRC32
            file_crc = zlib.crc32(raw) & 0xFFFFFFFF
            fname_bytes = fname.encode('utf-8')[:32].ljust(32, b'\x00')
            size_bytes = len(raw).to_bytes(4, 'big')
            crc_bytes = file_crc.to_bytes(4, 'big')
            payload_stream = fname_bytes + size_bytes + crc_bytes + raw

            print(f"[TX] {fname} | Size: {len(raw)} B | CRC32: {file_crc:08X}")

            # 1. Pre/Between marker ('PRE!')
            marker_len = self.pre_frames if f_idx == 0 else self.between_frames
            for p in range(marker_len):
                header = b'PRE!' + p.to_bytes(2, 'big') + marker_len.to_bytes(2, 'big')
                self.all_packets.append(np.frombuffer(header + (b'\x55' * 884), dtype=np.uint8))

            # 2. File chunks ('FILE') + Parity packets ('PAR!')
            chunk_size = 883
            total_pkts = (len(payload_stream) + chunk_size - 1) // chunk_size
            file_packets = []
            group_xor = np.zeros(chunk_size, dtype=np.uint8)
            group_idx = 0

            for idx in range(total_pkts):
                chunk = payload_stream[idx * chunk_size : (idx + 1) * chunk_size]
                if len(chunk) < chunk_size:
                    chunk += b'\x00' * (chunk_size - len(chunk))

                chunk_arr = np.frombuffer(chunk, dtype=np.uint8)
                group_xor ^= chunk_arr

                header = b'FILE' + bytes([file_id]) + idx.to_bytes(2, 'big') + total_pkts.to_bytes(2, 'big')
                file_packets.append(np.frombuffer(header + chunk, dtype=np.uint8))

                # Minden parity_group csomag után vagy a fájl végén küldünk 1 PAR! csomagot
                if (idx + 1) % self.parity_group == 0 or (idx + 1) == total_pkts:
                    par_header = b'PAR!' + bytes([file_id]) + group_idx.to_bytes(2, 'big') + total_pkts.to_bytes(2, 'big')
                    file_packets.append(np.frombuffer(par_header + group_xor.tobytes(), dtype=np.uint8))
                    group_xor = np.zeros(chunk_size, dtype=np.uint8)
                    group_idx += 1

            # 3. Packet Interleaving (mély fading-beszakadások szétszórása)
            if self.interleave_stride > 1 and len(file_packets) > self.interleave_stride:
                interleaved_packets = []
                for offset in range(self.interleave_stride):
                    interleaved_packets.extend(file_packets[offset::self.interleave_stride])
                file_packets = interleaved_packets

            for _ in range(self.repeat_count):
                self.all_packets.extend(file_packets)

            file_id = (file_id % 250) + 1

        # 4. Trailing flush frames
        for _ in range(15):
            self.all_packets.append(np.frombuffer(b'PRE!' + (b'\x55' * 888), dtype=np.uint8))

        print(f"[TX] Loaded {len(file_list)} files ({len(self.all_packets)} total frames on air).")

    def handle_trig(self, msg):
        if not self.all_packets or self.pkt_idx >= len(self.all_packets):
            return
        if not self.notified_watchdog:
            self.message_port_pub(pmt.intern("watchdog"), pmt.from_long(len(self.all_packets) + 10))
            self.notified_watchdog = True

        pkt = self.all_packets[self.pkt_idx]
        self.pkt_idx += 1
        pdu = pmt.cons(pmt.PMT_NIL, pmt.init_u8vector(len(pkt), pkt.tolist()))
        self.message_port_pub(pmt.intern("out"), pdu)
