"""Offline W120L phone transport. Only QEMU's virtual classic Bluetooth radio."""
from lgwire import Protocol
import mmap,ctypes,struct,sys,os
from struct import pack,unpack_from
# The Windows section ends at the emulated controller. The guest sees
# ordinary HCI events and ACL data on ttyHS99. See msm_bcm4343.inc.
# Words 0..3 are magic, flags, link epoch, command. 4..7 are queue
# counters, 11 is a heartbeat, 12 the SSP number and 14 the session flag.
NAME=r'Local\W120L-HCI-Phone-v1'
SIZE=4096+128*2048
def u16(b,i=0):return unpack_from('<H',b,i)[0]
def be(n):return pack('>H',n)
def le(n):return pack('<H',n)
def log(*args):
    if sys.stdout and (os.getenv('W120L_BT_TRACE') or args[0] not in ('ACL','signal')):print(*args,flush=True)
def crc(data):
    c=255
    for b in data:
        c^=b
        for i in range(8):c=(c>>1)^(0xe0 if c&1 else 0)
    return 255-c
class Radio:
    def __init__(self):
        k=ctypes.WinDLL('kernel32')
        k.OpenFileMappingW.restype=ctypes.c_void_p
        h=k.OpenFileMappingW(6,0,NAME)
        if not h:raise ConnectionError('Start the watch with a release launcher first.')
        try:self.mem=mmap.mmap(-1,SIZE,tagname=NAME)
        finally:k.CloseHandle(ctypes.c_void_p(h))
        if self[0]!=0x42543101:
            self.close()
            raise ConnectionError('Wrong radio version')
    def close(self):self.mem.close()
    def __getitem__(self,i):return unpack_from('<I',self.mem,i*4)[0]
    def __setitem__(self,i,n):struct.pack_into('<I',self.mem,i*4,n&0xffffffff)
    def send(self,cid,p):
        if len(p)>1017:raise ValueError('Bluetooth MTU')
        n=self[6]
        if (n-self[7])%2**32>=64:raise BufferError('Bluetooth queue full')
        a=4096+2048*(64+n%64)
        self.mem[a:a+8+len(p)]=pack('<IHH',len(p)+4,len(p),cid)+p
        self[6]=n+1
    def receive(self):
        while self[5]!=self[4]:
            t=self[5];a=4096+2048*(t%64)
            n,l,c=unpack_from('<IHH',self.mem,a)
            p=self.mem[a+8:a+4+n]
            self[5]=t+1
            if 4<=n<=2044 and n==l+4:yield c,p

class Connection:
    def __init__(self,r,channel=0):
        self.r=r;self.ident=0;self.channels={};self.opened=set()
        self.closed=False;self.tx_started=False;self.channel=channel;self.dlci=channel*2;self.buf=bytearray()
        self.epoch=r[2];self.replies={};self.outbound=[];self.credit=0;self.lg=Protocol(self.queue,log,not bool(r[14]));self.started=False
    def sig(self,code,p,ident=None):
        if ident is None:
            self.ident=self.ident%255+1;ident=self.ident
        self.r.send(1,bytes((code,ident))+le(len(p))+p)
    def open(self,psm,local):
        self.sig(2,le(psm)+le(local))
    def signal(self,data):
        while len(data)>=4:
            code,id,n=unpack_from('<BBH',data);p=data[4:4+n];data=data[4+n:]
            if len(p)<n:return
            log('signal',code,id,p.hex())
            if code==3 and n>=8:
                remote,local,result,_=unpack_from('<4H',p)
                if not result:
                    self.channels[local]=remote
                    self.sig(4,le(remote)+le(0)+b'\x01\x02'+le(1017))
            elif code==4 and n>=4:
                local=u16(p)
                if local not in self.channels:continue
                self.sig(5,le(self.channels[local])+bytes(4),id)
                self.ready(local,1)
            elif code==5 and n>=6 and u16(p,4)==0:self.ready(u16(p),2)
            elif code==6:
                self.sig(7,p[:4],id)
                if u16(p)==0x41:self.closed=True
                self.channels.pop(u16(p),None)
            elif code==8:self.sig(9,p,id)
            elif code==10:self.sig(11,p[:2]+(bytes(6) if u16(p)==2 else le(1)),id)
            elif code==2:
                if u16(p)==1:
                    self.replies.pop(0x48,None);self.opened.discard(0x48)
                    self.channels[0x48]=u16(p,2)
                    self.sig(3,le(0x48)+p[2:4]+bytes(4),id)
                    self.sig(4,p[2:4]+le(0))
                else:self.sig(3,le(0)+p[2:4]+le(2)+le(0),id)
    def ready(self,local,flag):
        if local not in self.channels or local in self.opened:return
        self.replies[local]=self.replies.get(local,0)|flag
        if self.replies[local]!=3:return
        self.opened.add(local)
        if local==0x40:
            query=bytes.fromhex('35111c00004c6000001000800000805f4b4448 01f0 35050a0000ffff 00')
            self.r.send(self.channels[local],b'\x06\x00\x01'+be(len(query))+query)
        if local==0x41:self.frame(0,0x3f)
    def frame(self,dlci,ctrl=0xef,data=b'',cr=True):
        a=dlci*4+1+2*int(cr)
        l=len(data)
        head=bytes((a,ctrl))+ (bytes((2*l+1,)) if l<128 else le(2*l))
        b=head+data+bytes((crc(head[:2] if ctrl&0xef==0xef else head),))
        self.r.send(self.channels[0x41],b)
    def mcc(self,typ,p):self.frame(0,0xef,bytes((typ,len(p)*2+1))+p)
    def rfcomm(self,p):
        if len(p)<4:return
        d=p[0]>>2;c=p[1];pos=3 if p[2]&1 else 4
        n=p[2]>>1 if pos==3 else u16(p,2)>>1
        if crc(p[:2] if c&0xef==0xef else p[:pos])!=p[-1]:return
        if c==0x73:
            if d==0:self.mcc(0x83,bytes((self.dlci,0xf0,7,0))+le(900)+bytes((0,7)))
            else:self.mcc(0xe3,bytes((4*d+3,0x8d)))
        elif c==0x53:
            self.frame(d,0x73,cr=False)
            self.closed=True
        elif c in (0x0f,0x1f):self.closed=True
        elif c in (0xef,0xff):
            if c==0xff and d:self.credit+=p[pos];pos+=1
            v=p[pos:pos+n]
            if not d and len(v)>=2:
                if v[0]==0x81:
                    self.credit=v[9];self.frame(self.dlci,0x3f)
                elif v[0]&2:self.mcc(v[0]&~2,v[2:])
                if v[0] in (0xe1,0xe3) and not self.started:
                    self.started=True;self.lg.start()
            if d==self.dlci and v:
                self.buf.extend(v)
                h=bytes((4*d+3,255))
                self.r.send(self.channels[0x41],h+bytes((1,1,crc(h))))
                self.messages()
    def queue(self,wire):
        for start in range(0,len(wire),500):self.outbound.append(wire[start:start+500])
    def messages(self):self.lg.consume(self.buf)
    def packet(self,cid,p):
        log('ACL',hex(cid),p[:100].hex())
        if cid==1:self.signal(p)
        if cid==0x40:
            k=p.find(b'\x19\x00\x03\x08')
            if k>=0 and k+4<len(p) and bytes.fromhex('00004c6000001000800000805f4b4448') in p:
                self.channel=p[k+4];self.dlci=self.channel*2
                log('LG RFCOMM channel',self.channel)
                self.open(3,0x41)
        if cid==0x41:self.rfcomm(p)
        if cid==0x48 and p and p[0] in (2,6):
            self.r.send(self.channels[cid],bytes((p[0]+1,))+p[1:3]+be(5)+(bytes(5) if p[0]==2 else bytes.fromhex('0002350000')))
    def start(self):
        self.tx_started=True
        self.open(3,0x41) if self.channel else self.open(1,0x40)
    def pump(self):
        for c,p in self.r.receive():self.packet(c,p)
        if self.closed:return
        if not self.tx_started and self.r[1]&16:self.start()
        if self.lg.connected:
            self.r[14]=1
        while self.credit and self.outbound:
            self.frame(self.dlci,0xef,self.outbound.pop(0));self.credit-=1
