import struct, os

# Read-only GPT and ext4 lookup for the offline packaging tests.
from pathlib import Path
img_path = Path(os.environ.get('W120L_EMMC',Path(__file__).resolve().parents[3]/'release/win64/stock/emmc.img'))
f = open(img_path, "rb")

# Parse GPT header at LBA 1 (offset 512)
f.seek(512)
hdr = f.read(92)
assert hdr[:8] == b"EFI PART", "Not GPT"
part_lba, num_parts, part_sz = struct.unpack_from("<QII", hdr, 72)

# Partition 30 (1-based -> index 29) = rootfs!
f.seek(part_lba * 512 + 29 * part_sz)
ent = f.read(part_sz)
first_lba, last_lba = struct.unpack_from("<QQ", ent, 32)
name = ent[56:128].decode("utf-16-le").rstrip("\x00")
print(f"p30: {name} LBA {first_lba}..{last_lba}")
part_off = first_lba * 512

# Read ext4 superblock at part_off + 1024
f.seek(part_off + 1024)
sb = f.read(1024)
inodes_per_grp, = struct.unpack_from("<I", sb, 40)
log_blk_sz, = struct.unpack_from("<I", sb, 24)
inode_sz, = struct.unpack_from("<H", sb, 88)
desc_sz, = struct.unpack_from("<H", sb, 254)
if desc_sz == 0: desc_sz = 32
blk_sz = 1024 << log_blk_sz
print(f"ext4 blk_sz={blk_sz} inode_sz={inode_sz} inodes_per_grp={inodes_per_grp} desc_sz={desc_sz}")

def read_blk(b):
    f.seek(part_off + b * blk_sz)
    return f.read(blk_sz)

def read_inode(ino):
    grp = (ino - 1) // inodes_per_grp
    idx = (ino - 1) % inodes_per_grp
    gdt_blk = 1 if blk_sz > 1024 else 2
    f.seek(part_off + gdt_blk * blk_sz + grp * desc_sz)
    gd = f.read(desc_sz)
    itbl_lo, = struct.unpack_from("<I", gd, 8)
    f.seek(part_off + itbl_lo * blk_sz + idx * inode_sz)
    return f.read(inode_sz)

def read_file_data(inode):
    mode, uid, size_lo = struct.unpack_from("<HHI", inode, 0)
    flags, = struct.unpack_from("<I", inode, 32)
    i_block = inode[40:100]
    if flags & 0x80000: # extents
        def walk_ext(buf):
            magic, entries, max_ent, depth = struct.unpack_from("<HHHH", buf, 0)
            assert magic == 0xf30a
            out = {}
            if depth == 0:
                for i in range(entries):
                    ee_blk, ee_len, ee_hi, ee_lo = struct.unpack_from("<IHHI", buf, 12 + i*12)
                    phys = (ee_hi << 32) | ee_lo
                    real_len = ee_len if ee_len <= 32768 else ee_len - 32768
                    for k in range(real_len):
                        out[ee_blk + k] = phys + k
            else:
                for i in range(entries):
                    ei_blk, ei_lo, ei_hi = struct.unpack_from("<IIH", buf, 12 + i*12)
                    leaf = read_blk((ei_hi << 32) | ei_lo)
                    out.update(walk_ext(leaf))
            return out
        global last_blocks; bmap = last_blocks = walk_ext(i_block)
        res = bytearray()
        nblks = (size_lo + blk_sz - 1) // blk_sz
        for b in range(nblks):
            if b in bmap:
                res.extend(read_blk(bmap[b]))
            else:
                res.extend(b"\x00" * blk_sz)
        return bytes(res[:size_lo])
    else:
        return inode[40:40+size_lo]

def lookup(path):
    ino = 2
    for comp in path.strip("/").split("/"):
        data = read_file_data(read_inode(ino))
        pos = 0
        found = None
        while pos + 8 <= len(data):
            e_ino, rec_len, name_len, ftype = struct.unpack_from("<IHBB", data, pos)
            if rec_len == 0: break
            nm = data[pos+8:pos+8+name_len].decode("utf-8", "ignore")
            if e_ino and nm == comp:
                found = e_ino
                break
            pos += rec_len
        if found is None:
            raise FileNotFoundError(f"{comp} in {path}")
        ino = found
    return read_file_data(read_inode(ino))




