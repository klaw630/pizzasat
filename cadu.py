import sys
import glob
import zlib
import os
from datetime import datetime, timedelta

PARITY_GROUP = 4         # Must match TX parity_group
FRAME_AIR_SEC = (1024 * 8 * 2) / 70000.0  # ~0.2341 s per CADU frame at 70 kbps FEC 1/2
BURST_GAP_SEC = 11.5     # TX_PAUSE_MS (10.0 s) + sensor/GPS readout (~1.5 s)

if len(sys.argv) > 1:
    cadu_file = sys.argv[1]
else:
    cadu_files = glob.glob("**/*.cadu", recursive=True)
    if not cadu_files:
        print("No .cadu file found!")
        sys.exit(1)
    cadu_file = max(cadu_files, key=os.path.getmtime)

file_end_time = datetime.fromtimestamp(os.path.getmtime(cadu_file))

with open(cadu_file, "rb") as f:
    data = f.read()

print(f"Processing: {cadu_file} ({len(data)} bytes)")

asm = b'\x1A\xCF\xFC\x1D'
rx_stream = bytearray()
frame_meta = []  # Tracks (stream_offset, cadu_frame_index)
pos = 0
cadu_frame_idx = 0

while True:
    idx_asm = data.find(asm, pos)
    if idx_asm == -1 or idx_asm + 1024 > len(data):
        break
    body = data[idx_asm + 4 : idx_asm + 4 + 892]
    if body.count(0) <= 800:
        frame_meta.append((len(rx_stream), cadu_frame_idx))
        rx_stream.extend(body)
    pos = idx_asm + 1024
    cadu_frame_idx += 1

total_cadu_frames = max(1, cadu_frame_idx)

def stream_pos_to_frame_idx(s_offset):
    best = 0
    for off, f_idx in frame_meta:
        if off <= s_offset:
            best = f_idx
        else:
            break
    return best

files = {}
s_pos = 0

while s_pos + 9 <= len(rx_stream):
    tag = rx_stream[s_pos : s_pos + 4]
    if tag in (b'FILE', b'PAR!'):
        file_id = rx_stream[s_pos + 4]
        idx_val = int.from_bytes(rx_stream[s_pos+5 : s_pos+7], 'big')
        tot = int.from_bytes(rx_stream[s_pos+7 : s_pos+9], 'big')

        if 0 < file_id <= 250 and 0 < tot < 65535:
            f_idx = stream_pos_to_frame_idx(s_pos)
            if file_id not in files:
                files[file_id] = {
                    'total': tot,
                    'chunks': {},
                    'parity': {},
                    'first_frame': f_idx,
                    'last_frame': f_idx,
                }
            files[file_id]['total'] = tot
            files[file_id]['last_frame'] = max(files[file_id]['last_frame'], f_idx)

            payload = rx_stream[s_pos+9 : s_pos+9+883]
            if len(payload) < 883:
                payload += b'\x00' * (883 - len(payload))

            if tag == b'FILE' and idx_val < tot:
                files[file_id]['chunks'][idx_val] = payload
            elif tag == b'PAR!':
                files[file_id]['parity'][idx_val] = payload
            s_pos += 9 + 883
            continue
    s_pos += 1

print("len:", len(data), "mod 1024:", len(data) % 1024)
print("ASM:", data.count(asm), "| PRE!:", data.count(b"PRE!"), "| FILE:", data.count(b"FILE"), "| PAR!:", data.count(b"PAR!"))

if not files:
    print("No valid 'FILE' data found.")
    sys.exit(0)

out_dir = "vett_fajlok"
os.makedirs(out_dir, exist_ok=True)

ordered_bursts = sorted(files.items(), key=lambda kv: kv[1]['first_frame'])
num_bursts = len(ordered_bursts)

for idx, (file_id, info) in enumerate(ordered_bursts, start=1):
    tot = info['total']
    chunks = info['chunks']
    parity = info['parity']
    recovered_count = 0

    # Erasure Recovery
    num_groups = (tot + PARITY_GROUP - 1) // PARITY_GROUP
    for g in range(num_groups):
        if g not in parity:
            continue
        start_i = g * PARITY_GROUP
        end_i = min(start_i + PARITY_GROUP, tot)
        missing_in_group = [i for i in range(start_i, end_i) if i not in chunks]

        if len(missing_in_group) == 1:
            target_i = missing_in_group[0]
            rec = bytearray(parity[g])
            for i in range(start_i, end_i):
                if i != target_i:
                    c = chunks[i]
                    for b in range(883):
                        rec[b] ^= c[b]
            chunks[target_i] = bytes(rec)
            recovered_count += 1

    raw_assembled = bytearray()
    for i in range(tot):
        raw_assembled.extend(chunks.get(i, b'\x00' * 883))

    fname = raw_assembled[:32].rstrip(b'\x00').decode('utf-8', errors='replace')
    crc_valid = False
    crc_hex = "00000000"

    if not fname or 0 not in chunks:
        fname = f"unknown_{idx}.bin"
        file_content = raw_assembled[40:]
        crc_status = "HEADER MISSING (CRC N/A)"
    else:
        exact_size = int.from_bytes(raw_assembled[32:36], 'big')
        expected_crc = int.from_bytes(raw_assembled[36:40], 'big')
        file_content = raw_assembled[40 : 40 + exact_size]
        actual_crc = zlib.crc32(file_content) & 0xFFFFFFFF
        crc_hex = f"{actual_crc:08X}"

        if actual_crc == expected_crc:
            crc_valid = True
            crc_status = f"CRC32 OK ({crc_hex})"
        else:
            crc_status = f"CRC32 MISMATCH! Expected {expected_crc:08X}, got {crc_hex}"

    # Calculate chronological timestamp for this burst
    remaining_frames = max(0, total_cadu_frames - info['first_frame'])
    later_pauses = max(0, num_bursts - idx)
    offset_sec = (remaining_frames * FRAME_AIR_SEC) + (later_pauses * BURST_GAP_SEC)
    burst_time = file_end_time - timedelta(seconds=offset_sec)
    stamp = burst_time.strftime("%Y-%m-%d %H:%M:%S")

    out_path = os.path.join(out_dir, fname)

    if fname == "tlm.txt":
        text_body = file_content.decode('utf-8', errors='replace').strip()
        crc_line = f"crc32: true ({crc_hex})" if crc_valid else f"crc32: false ({crc_hex})"
        with open(out_path, "a", encoding="utf-8") as out:
            out.write(f"\n--{stamp}--\n{text_body}\n{crc_line}\n")
    else:
        with open(out_path, "wb") as out:
            out.write(file_content)

    missing = tot - len(chunks)
    print(f"[{idx} | ID={file_id} | {stamp}] {fname} ({len(file_content)} B) | Pkts: {len(chunks)}/{tot} (Recovered: {recovered_count}, Missing: {missing}) | {crc_status}")
