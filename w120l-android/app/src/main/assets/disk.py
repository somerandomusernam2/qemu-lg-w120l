"""Start the stock watch with the offline controller and a session or saved disk."""
from pathlib import Path
import os
import subprocess

BOOT = 'console=ttyHSL0,115200,n8 uart_console=enable mdss_mdp.panel=0:dsi:0:qcom,mdss_dsi_lgd_lg4237_cmd root=/dev/mmcblk0p30 rootwait ro init=/bin/sh lge.rev=rev_b webOSboot.hardware=w2revb WBOOT="(until /bin/pidof sam; do /bin/sleep 1; done; /bin/ip link add name wlan0 address 02:12:00:00:00:03 type dummy; /usr/sbin/sleepd) & exec /sbin/init" -c eval${IFS}$WBOOT'

import mmap, sys, fcntl
import secrets
import struct
import tempfile
import time

def make_snapshot(path,base):
    """Empty QCOW2 scratch disk, no allocated guest sectors or system patches."""
    cluster=65536
    backing=Path(os.path.relpath(base,path.parent)).as_posix().encode('utf-8')
    fmt=b'raw' if base.suffix=='.img' else b'qcow2'
    if base.stat().st_size<262144:raise ValueError('Missing or incomplete backing file')
    data=bytearray(4*cluster)
    struct.pack_into('>4sIQIIQIIQQIIQQQQII',data,0,b'QFI\xfb',3,128,len(backing),16,
                     1<<32,0,8,3*cluster,cluster,1,0,0,0,0,0,4,104)
    struct.pack_into('>II5s',data,104,0xe2792aca,len(fmt),fmt)
    data[128:128+len(backing)]=backing
    struct.pack_into('>Q',data,cluster,2*cluster)
    struct.pack_into('>4H',data,2*cluster,1,1,1,1)
    staging=path.with_suffix('.creating')
    with staging.open('wb') as out:
        out.write(data)
        out.flush()
        os.fsync(out.fileno())
    staging.rename(path)

def restarting(tail):
    return b'Going down for restart now' in tail and b'get_dload_mode(0)' in tail

def mapping(path,size):
    fd=os.open(path,os.O_CREAT|os.O_RDWR|os.O_NOFOLLOW,0o600)
    try:
        os.ftruncate(fd,size)
        return mmap.mmap(fd,size)
    finally:os.close(fd)

