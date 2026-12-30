import os
import io
import glob
import pmt
import numpy as np
from gnuradio import gr

class blk(gr.basic_block):
    def __init__(self, image_path="C:/Users/Bazsi/Documents/live_output/testpics", max_width=512, pre_frames=15, between_frames=4):
        gr.basic_block.__init__(
            self,
            name='CCSDS Sequential Image Transmitter',
            in_sig=None,
            out_sig=None
        )
        self.image_path = image_path
        self.max_width = max_width
        self.pre_frames = pre_frames
        self.between_frames = between_frames
        self.message_port_register_in(pmt.intern("trig"))
        self.message_port_register_out(pmt.intern("out"))
        self.set_msg_handler(pmt.intern("trig"), self.handle_trig)

        self.image_list = []
        if os.path.isdir(self.image_path):
            for ext in ("*.jpg", "*.jpeg", "*.png", "*.JPG", "*.PNG"):
                self.image_list.extend(glob.glob(os.path.join(self.image_path, ext)))
            self.image_list = sorted(list(set(self.image_list)))
        elif os.path.exists(self.image_path):
            self.image_list = [self.image_path]

        print(f"[TX] Talált képek száma: {len(self.image_list)}")
        self.file_idx = 0
        self.img_id = 1
        self.packets = []
        self.pkt_idx = 0
        self._load_next_image(is_first=True)

    def _load_next_image(self, is_first=False):
        raw = b""
        if self.image_list:
            current_img = self.image_list[self.file_idx]
            print(f"[TX] Küldés ({self.file_idx + 1}/{len(self.image_list)}, ID={self.img_id}): {os.path.basename(current_img)}")
            self.file_idx = (self.file_idx + 1) % len(self.image_list)
            try:
                from PIL import Image
                img = Image.open(current_img).convert("RGB")
                if self.max_width > 0 and img.width > self.max_width:
                    ratio = self.max_width / float(img.width)
                    new_h = int(float(img.height) * ratio)
                    img = img.resize((self.max_width, new_h))
                buf = io.BytesIO()
                img.save(buf, format="JPEG", quality=80)
                raw = buf.getvalue()
            except Exception as e:
                print(f"[TX HIBA] Kép konverzió sikertelen: {e}")
                with open(current_img, "rb") as f:
                    raw = f.read()
        else:
            raw = b"NO_IMAGE_FOUND" * 100

        self.packets = []

        # 1. Tesztjel: az első kép előtt Pre_Frames (pl. 15), a többi kép között Between_Frames (4 keret ≈ 1 mp)
        marker_len = self.pre_frames if is_first else self.between_frames
        for p in range(marker_len):
            header = b'PRE!' + p.to_bytes(2, 'big') + marker_len.to_bytes(2, 'big')
            self.packets.append(np.frombuffer(header + (b'\x55' * 884), dtype=np.uint8))

        # 2. Képcsomagok ('IMGP' + img_id + pkt_idx + total_pkts + 883B adat = 892B)
        chunk_size = 883
        total_pkts = (len(raw) + chunk_size - 1) // chunk_size
        for idx in range(total_pkts):
            chunk = raw[idx * chunk_size : (idx + 1) * chunk_size]
            if len(chunk) < chunk_size:
                chunk += b'\x00' * (chunk_size - len(chunk))
            header = b'IMGP' + bytes([self.img_id]) + idx.to_bytes(2, 'big') + total_pkts.to_bytes(2, 'big')
            self.packets.append(np.frombuffer(header + chunk, dtype=np.uint8))

        self.img_id = (self.img_id % 250) + 1
        self.pkt_idx = 0

    def handle_trig(self, msg):
        if not self.packets:
            return
        pkt = self.packets[self.pkt_idx]
        self.pkt_idx += 1
        pdu = pmt.cons(pmt.PMT_NIL, pmt.init_u8vector(len(pkt), pkt.tolist()))
        self.message_port_pub(pmt.intern("out"), pdu)

        if self.pkt_idx >= len(self.packets):
            self._load_next_image(is_first=False)