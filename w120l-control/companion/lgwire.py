"""W120L PeerMessageProtocol, varint delimited as used by BluetoothWorker."""
ADDRESS='02:12:00:00:00:01'
def var(n):
    if n<0:n+=1<<64
    out=bytearray()
    while n>=128:
        out.append(n&127|128);n>>=7
    out.append(n)
    return bytes(out)
def read(b,i=0):
    n=0
    for shift in range(0,70,7):
        c=b[i];i+=1;n|=(c&127)<<shift
        if not c&128:return n,i
    raise ValueError('invalid varint')
def field(k,v):
    if isinstance(v,int):return var(k<<3)+var(v)
    if isinstance(v,str):v=v.encode()
    return var(k<<3|2)+var(len(v))+v
def pb(*items):return b''.join(field(k,v) for k,v in items)
def parse(b):
    d={};i=0
    while i<len(b):
        tag,i=read(b,i)
        t=tag&7
        if not t:v,i=read(b,i)
        else:
            if t==2:n,i=read(b,i)
            elif t in (1,5):n=8 if t==1 else 4
            else:raise ValueError('invalid wire type')
            if i+n>len(b):raise ValueError('truncated message')
            v=b[i:i+n];i+=n
        d.setdefault(tag>>3,[]).append(v)
    return d
def one(d,k,default=b''):return d.get(k,[default])[0]
def hello(first):
    return pb((1,420099),(2,ADDRESS),(3,int(first)),(4,1),(5,1),
              (6,pb((1,'protocol_version'),(2,'1'))),(6,pb((1,'critical_update_version'),(2,'1'))))
def prop(key,v,file='qpair_pref'):
    t,f=(1,5) if type(v)==bool else (3,7) if type(v)==int else (0,4)
    return field(1,pb((1,file),(2,key),(3,t),(f,v)))
def identity():
    return b''.join(prop(k,v) for k,v in dict(device_name='Offline Phone',bluetooth_address=ADDRESS,
        device_type='phone',device_model_name='Offline Phone',is_once_paired=True,device_manufacturer='LGE',version=420099,build_version_sdk=23,
        build_country='KR',build_operator='OPEN',is_on=True,setup_complete=True).items())
class Protocol:
    def __init__(self,queue,log,first=True):
        self.queue=queue;self.log=log;self.first=first
        self.accepted=self.returned=self.sent=False
        self.on_message=None;self.properties={};self.mid=0;self.acks=set()
    @property
    def connected(self):
        return (self.accepted and self.sent and self.identity_id in self.acks
                and 'qpair_pref/device_name' in self.properties)

    def send(self,kind,k,value):
        self.mid+=1
        packet=field(4,self.mid)
        payload=field(1,kind)+field(4,packet+(value if k==4 else b''))
        if k!=4:payload+=field(k,value)
        self.log('TX',self.mid,kind,len(payload))
        self.queue(var(len(payload))+payload)
        return self.mid
    def start(self):
        self.send(5,7,hello(self.first))
    def consume(self,buf):
        while buf:
            try:n,i=read(buf)
            except IndexError:return
            if n>2**20:raise ValueError('oversized LG message')
            if len(buf)<n+i:return
            raw=bytes(buf[i:i+n]);del buf[:i+n]
            d=parse(raw);typ=one(d,1,0);packet=parse(one(d,4))
            mid=one(packet,4,0)
            self.log('RX',mid,typ,len(raw))
            if typ==2 and one(packet,1,0)==31:
                if self.sent and one(packet,5,0)==self.identity_id:
                    self.acks.add(self.identity_id)
                continue
            if mid:self.send(2,4,pb((1,31),(5,mid)))
            if typ in (0,3,8) and self.on_message:
                self.on_message(typ,parse(one(d,{0:2,3:5,8:10}[typ])))
            if typ==5:
                hs=parse(one(d,7))
                self.log('Watch handshake',hs)
                self.send(6,8,field(1,1));self.returned=True
            elif typ==6:
                answer=one(parse(one(d,8)),1,0)
                self.log('Watch handshake response',answer)
                self.accepted=answer==1
                if not self.accepted:raise ValueError(f"LG declined the handshake ({answer})")
            elif typ==4:
                for p in parse(one(d,6)).get(1,[]):
                    e=parse(p);key=(one(e,1)+b'/'+one(e,2)).decode('utf8','replace')
                    self.properties[key]=next((one(e,k) for k in (4,5,6,7,8) if k in e),None)
                    self.log('Property',key,self.properties[key])
            if self.returned and self.accepted and not self.sent:
                self.sent=True;self.identity_id=self.send(4,6,identity())

