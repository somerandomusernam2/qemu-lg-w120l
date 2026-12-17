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

def boot(dist,env,scratch,exe='qemu-system-arm',port=4444,serial='serial-bluetooth.log'):
    command=[str(dist/exe),'-nic','none','-M','lg-w120l','-smp','4','-accel','tcg,thread=multi',
             '-kernel','zImage','-dtb','dt_emu.dtb','-append',BOOT,
             '-drive','if=sd,file='+os.path.relpath(scratch,dist)+',format=qcow2',
             '-display','sdl,show-cursor=on','-qmp',f'tcp:127.0.0.1:{port},server,nowait',
             '-serial','file:'+serial]
    log=dist/serial
    while True:
        log.write_bytes(b'')
        with mapping(env['W120L_RADIO_FILE'],266240) as radio:
            radio[:] = bytes(len(radio))
        restart=False
        with mapping(env['W120L_RADIO_SESSION'],32) as state:
            state[20]=0
        with subprocess.Popen(command,cwd=dist,env=env,stdin=subprocess.DEVNULL) as vm:
            # On W120L the kernel finishes shutdown, then waits at the MSM
            # reset controller. Recreate devices and reopen the same scratch disk.
            offset=0
            tail=b''
            while vm.poll() is None:
                time.sleep(.5)
                if not log.exists():continue
                with log.open('rb') as stream:
                    stream.seek(offset)
                    tail=(tail+stream.read())[-8192:]
                    offset=stream.tell()
                if restarting(tail):
                    restart=True
                    with mapping(env['W120L_RADIO_SESSION'],32) as state:
                        state[20]=1
                    vm.wait(timeout=20)
                    break
        if not restart or vm.returncode:return vm.returncode
        print('Restarting watch with the current session...',flush=True)
        time.sleep(1)


def run(mode):
    dist=Path(__file__).resolve().parent.parent
    tmp=dist/'tmp'
    os.umask(0o077)
    tmp.mkdir(mode=0o700,exist_ok=True)
    if tmp.is_symlink() or tmp.stat().st_uid!=os.geteuid() or tmp.stat().st_mode & 0o077:
        raise RuntimeError('Use a private writable Linux directory and chmod 700 tmp.')
    stock=dist/'stock'
    base=stock/('emmc.img' if mode=='stock' else 'native-bt.qcow2')
    if (stock/'emmc.img').stat().st_size != 1<<32:
        raise ValueError('Incomplete W120L10i eMMC. Extract the full release.')
    env=os.environ.copy()
    env.pop('W120L_OFFLINE_PEER',None)
    env.update(W120L_BCM4343='1',W120L_AIR='1',TMP=str(tmp),TEMP=str(tmp))
    env.setdefault('MSM_CLOCK_DIV','2')
    env['W120L_RADIO_FILE']=str(tmp/'radio')
    env['W120L_RADIO_SESSION']=str(tmp/'bond')
    with (tmp/'watch.lock').open('a+b') as lock:
        try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except OSError:raise RuntimeError('This release is already running.')
        with mapping(tmp/'bond',32) as bond:
            bond[:] = bytes(32)
            try:
                return session_run(dist,tmp,base,mode,env,bond)
            finally:
                (tmp/'radio').unlink(missing_ok=True)
                (tmp/'bond').unlink(missing_ok=True)

def mapping(path,size):
    fd=os.open(path,os.O_CREAT|os.O_RDWR|os.O_NOFOLLOW,0o600)
    try:
        os.ftruncate(fd,size)
        return mmap.mmap(fd,size)
    finally:os.close(fd)

def session_run(dist,tmp,base,mode,env,bond):
        if mode!='save':
            with tempfile.TemporaryDirectory(prefix='radio-',dir=tmp) as session:
                scratch=Path(session)/'session.qcow2'
                make_snapshot(scratch,base)
                return boot(dist,env,scratch,serial='serial-'+mode+'.log')

        save=dist/'save'
        save.mkdir(exist_ok=True)
        disk=save/'watch.qcow2'
        key=save/'phone.bin'
        if not disk.exists():
            make_snapshot(disk,base)
        else:
            # Only resume our saved overlay. Never replace an unreadable save.
            with disk.open('rb') as f:
                header=f.read(256)
            expected=b'../stock/native-bt.qcow2'
            if (header[:4]!=b'QFI\xfb' or header[8:20]!=struct.pack('>QI',128,len(expected))
                    or header[128:128+len(expected)]!=expected):
                raise ValueError('Unrecognized watch.qcow2. Your save was left in place.')
            if key.exists():
                data=key.read_bytes()
                if len(data)!=20:raise ValueError('Invalid save/phone.bin. Restore the saved pair together.')
                bond[:20]=data
        code=boot(dist,env,disk,serial='serial-save.log')
        if code==0:
            # Only the simulated phone bond is kept outside the guest disk.
            pending=save/'phone.new'
            pending.write_bytes(bond[:20])
            pending.replace(key)
        return code

if __name__=='__main__':
    if sys.argv[1:] not in (['stock'],['modified'],['save']):
        raise SystemExit('Choose run.sh, run-modified.sh or run-save.sh.')
    try:raise SystemExit(run(sys.argv[1]))
    except (OSError,ValueError,RuntimeError) as e:raise SystemExit(str(e))

