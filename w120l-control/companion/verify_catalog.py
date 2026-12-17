"""Compare every allocated cluster against the English preset and stock services."""
from pathlib import Path
import struct
import fs

SIZE=65536
def clusters(path):
    data=Path(path).read_bytes()
    def pointer(offset):
        return struct.unpack_from(">Q",data,offset)[0] & ((1<<62)-1)
    l1=pointer(40)
    for index in range(struct.unpack_from(">I",data,36)[0]):
        l2=pointer(l1+8*index)
        if not l2:continue
        for i in range(SIZE//8):
            start=pointer(l2+8*i)
            if start:
                yield (index*8192+i)*SIZE,data[start:start+SIZE]

english=dict(clusters(Path(fs.img_path).with_name('english.qcow2')))
native=dict(clusters(Path(fs.img_path).with_name('native-bt.qcow2')))
allowed=set()
for name in ('/etc/palm/sam-conf.json','/etc/init/sam.conf'):
    fs.lookup(name)
    allowed.update(fs.part_off+b*4096 for b in fs.last_blocks.values())
for addr,block in native.items():
    fs.f.seek(addr)
    original=english.get(addr,fs.f.read(SIZE))
    for i in range(0,SIZE,4096):
        if original[i:i+4096]!=block[i:i+4096]:
            assert addr+i in allowed
            print('catalog change',hex(addr+i))
for name in ('/usr/sbin/bluetooth-manager','/usr/sbin/watch-manager','/usr/sbin/bsa_server','/usr/lib/libbsa.so',
            '/etc/init/bluetooth.conf','/etc/init/bluetooth.override','/etc/init/bluetooth-manager.conf','/etc/init/bluetooth-manager.override','/etc/init/watch-manager.conf','/etc/init/watch-manager.override'):
    fs.lookup(name)
    for b in fs.last_blocks.values():
        pos=fs.part_off+b*4096
        off=pos%SIZE
        block=native.get(pos-off,english.get(pos-off))
        if block:
            fs.f.seek(pos)
            assert fs.f.read(4096)==block[off:off+4096],name
    print('stock',name)
