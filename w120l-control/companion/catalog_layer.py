"""Build an offline catalog layer. Keep every stock Bluetooth and Watch Manager file."""
import fs,struct,sys
from pathlib import Path
from hashlib import sha256
C=65536
clusters={}
def patch(path,data):
    old=fs.lookup(path)
    assert len(data)<=len(old)
    if path.endswith(('.conf','.override','.json')):
        data=data.ljust(len(old),b' ')
    for off in range(0,len(data),4096):
        pos=fs.part_off+fs.last_blocks[off//4096]*4096
        n,start=divmod(pos,C)
        if n not in clusters:
            fs.f.seek(n*C)
            clusters[n]=bytearray(fs.f.read(C))
        block=data[off:off+4096]
        clusters[n][start:start+len(block)]=block
# Only SAM needs the local developer catalog. Do not turn on system
# developer services, a debug listener, or an external phone connection.
sam='/etc/palm/sam-conf.json'
cfg=fs.lookup(sam)
key=b'/var/luna/preferences/devmode_enabled'
assert key in cfg
patch(sam,cfg.replace(key,b'/tmp/w120l-local-apps'))
patch('/etc/init/sam.conf',b'''description "Watch application manager with local apps"
start on stopped configurator
stop on start_update
respawn
script
    mkdir -p /media/developer/apps/usr/palm/applications
    touch /tmp/w120l-local-apps
    exec /usr/sbin/sam
end script
post-start script
    pid=$(pidof sam)
    echo "-17" > /proc/$pid/oom_adj
    echo "-1000" > /proc/$pid/oom_score_adj
end script
''')
# Relative backing name resolved beside the preset. Every launcher adds snapshot=on.
tables=sorted({i//8192 for i in clusters})
count=4+len(tables)+len(clusters)
buf=bytearray(count*C)
def put(off,fmt,*args):struct.pack_into('>'+fmt,buf,off,*args)
put(0,'4sIQIIQIIQQIIQQQQII',b'QFI\xfb',3,128,13,16,1<<32,0,8,3*C,C,1,0,0,0,0,0,4,104)
put(104,'II5s',0xe2792aca,5,b'qcow2')
buf[128:141]=b'english.qcow2'
put(C,'Q',2*C)
put(2*C,str(count)+'H',*([1]*count))
for j,t in enumerate(tables):put(3*C+8*t,'Q',(1<<63)|(4+j)*C)
for j,n in enumerate(sorted(clusters)):
    k=(4+len(tables)+j)*C
    put((4+tables.index(n//8192))*C+8*(n%8192),'Q',(1<<63)|k)
    buf[k:k+C]=clusters[n]
with Path(sys.argv[1]).open('xb') as out:out.write(buf)
print(len(buf),sha256(buf).hexdigest())
