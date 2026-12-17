"""Build a single-cluster settings overlay for W120L10i_00, beside emmc.img."""
import hashlib,struct,sys
from pathlib import Path
folder=Path(sys.argv[1])
pos=0x1773f000  # /etc/palm/defaultSettings.json, p30, first extent block 12095
cluster=65536
with (folder/'emmc.img').open('rb') as f:
    f.seek(pos & -cluster)
    raw=f.read(cluster)
if hashlib.sha256(raw[-4096:]).hexdigest()!='5757f04c9339344609935fc3c7abcfa22b7e97e75cdd95e7662de5db264e202e':
    raise ValueError('Not the supported original settings block')
page=raw[-4096:].replace(b'"startupWizardCompletion": false',b'"startupWizardCompletion": true ').replace(b'"UI": "ko-KR"',b'"UI": "en-US"')
assert len(page)==4096 and b'"UI": "en-US"' in page and b'"startupWizardCompletion": true' in page
# QCOW2 v3 with a relative raw backing image. Header, refcount table,
# refcount block, L1, L2, and one data cluster. No compressed clusters.
data=bytearray(6*cluster)
def put(offset,fmt,*args):
    struct.pack_into('>'+fmt,data,offset,*args)
put(0,'4sIQIIQIIQQIIQQQQII',b'QFI\xfb',3,128,8,16,1<<32,0,8,3*cluster,cluster,1,0,0,0,0,0,4,104)
put(104,'II3s',0xe2792aca,3,b'raw')
data[128:136]=b'emmc.img'
put(cluster,'Q',2*cluster)
put(2*cluster,'6H',1,1,1,1,1,1)
put(3*cluster+8*(pos>>29),'Q',(1<<63)|4*cluster)
put(4*cluster+8*((pos>>16)%8192),'Q',(1<<63)|5*cluster)
data[5*cluster:]=raw[:-4096]+page
with (folder/'english.qcow2').open('xb') as f:
    f.write(data)
print('English settings overlay created')
