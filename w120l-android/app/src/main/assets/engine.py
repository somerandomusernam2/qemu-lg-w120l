"""Offline supervisor for the Android watch and LG companion."""
import os, sys, importlib.util, importlib.machinery
lib=os.environ['WATCH_LIB']
class Extensions:
    @staticmethod
    def find_spec(fullname,path=None,target=None):
        filename=lib+'/libpy_'+fullname+'.so'
        if os.path.isfile(filename):
            return importlib.util.spec_from_file_location(fullname,filename,
                loader=importlib.machinery.ExtensionFileLoader(fullname,filename))
sys.meta_path.insert(0,Extensions)
import time,json,subprocess,select,traceback,fcntl
from pathlib import Path
import disk,airphone,link,offline_apps,lgpackage,lgtransfer
from disk import mapping
sys.stdout=sys.stderr
os.umask(0o077)
mode=sys.argv[1]
def emit(key,value):
    line=(json.dumps({key:value},default=str)+'\n').encode()
    while line:line=line[os.write(1,line):]
last={}
def notify(key,value):
    if last.get(key)!=value:
        last[key]=value
        emit(key,value)
def transfer(m,what,file):
    if not m or not m.link or not m.link.lg.connected:raise ValueError('Connect the watch first.')
    t=m.transfer
    if t.job:raise ValueError('Wait for the current transfer.')
    if what in ('enable','disable'):
        t.start(t.developer_mode(what=='enable'));return
    p=Path('incoming')/Path(file).name
    if not 0<p.stat().st_size<=32*1024**2:raise ValueError('Select a file up to 32 MiB.')
    try:
        if what=='contacts':job=t.contacts(lgtransfer.load_contacts(p))
        elif what=='calendar':job=t.calendar(lgtransfer.calendar_bytes(p.read_bytes())[0])
        elif what=='app':
            ident,parts=offline_apps.package(p)
            local=p.suffix.lower()=='.zip'
            if not local and p.suffix.lower()!='.ipk':raise ValueError('Select a ZIP or IPK.')
            job=t.install(ident,lgpackage.pack(ident,parts) if local else p.read_bytes(),local)
        elif what=='media':job=t.media(p.name,p.read_bytes())
        else:raise ValueError('Unknown request')
        t.start(job)
    finally:p.unlink(missing_ok=True)
def run_vm(image,bond):
    last.clear()
    notify('status','Starting watch')
    notify('pair','Waiting for Bluetooth')
    args=[lib+'/libwatch.so','-nic','none','-M','lg-w120l','-smp','4','-accel','tcg,thread=multi',
          '-kernel','zImage','-dtb','dt_emu.dtb','-append',disk.BOOT,
          '-drive','if=sd,file='+str(image)+',format=qcow2','-display','none','-qmp','stdio',
          '-serial','file:serial.log']
    env=dict(os.environ,W120L_BCM4343='1',W120L_AIR='1',MSM_CLOCK_DIV='2',
             W120L_RADIO_FILE='tmp/radio',W120L_RADIO_SESSION='tmp/bond')
    with mapping('tmp/radio',airphone.SIZE) as r:r[:]=bytes(len(r))
    bond[20]=0
    Path('serial.log').write_bytes(b'')
    manager=None
    restart=ready=False
    closing=next_poll=0
    vm=subprocess.Popen(args,stdin=subprocess.PIPE,stdout=subprocess.PIPE,bufsize=0,env=env)
    def qmp(cmd,params=None):
        data=(json.dumps({'execute':cmd,'arguments':params or {},'id':cmd})+'\n').encode()
        vm.stdin.write(data)
    qbuf=ibuf=b''
    try:
        while vm.poll() is None:
            now=time.monotonic()
            if closing and now>closing:
                raise RuntimeError('Watch did not shut down in time')
            rd=select.select([0,vm.stdout.fileno()],[],[],.022)[0]
            if vm.stdout.fileno() in rd:
                chunk=os.read(vm.stdout.fileno(),65536)
                if not chunk:break
                qbuf+=chunk
                while b'\n' in qbuf:
                    line,qbuf=qbuf.split(b'\n',1)
                    if not line.startswith(b'{'):continue
                    msg=json.loads(line)
                    if 'QMP' in msg:qmp('qmp_capabilities')
                    elif 'error' in msg:emit('error',msg['error']['desc'])
                    elif msg.get('id')=='qmp_capabilities':
                        ready=True;notify('status','Booting webOS')
                    elif msg.get('id')=='qom-get':
                        state=json.loads(msg['return'])
                        emit('state',state)
                        if state.get('guest_online'):notify('status','Watch online')
            if 0 in rd:
                data=os.read(0,65536)
                if not data:
                    if not closing:
                        if not ready:vm.terminate();return False
                        qmp('quit');closing=now+10
                ibuf+=data
                while b'\n' in ibuf:
                    raw,ibuf=ibuf.split(b'\n',1)
                    req=json.loads(raw)
                    op=req['op']
                    try:
                        if op=='quit':
                            if not ready:vm.terminate();return False
                            if not closing:qmp('quit');closing=now+10
                        elif ready and not closing:
                            if op=='events':qmp('input-send-event',{'events':req['data']})
                            elif op=='cmd':qmp('qom-set',dict(path='/machine/w120l-hw',property='cmd',value=req['data']))
                            elif op=='connect' and manager:manager.connect()
                            elif op=='disconnect' and manager:manager.disconnect()
                            elif op in ('stop','cont'):qmp(op)
                            else:transfer(manager,op,req.get('data',''))
                    except Exception as e:emit('error',str(e))
            if not ready or closing:continue
            if not manager:
                try:manager=link.Link(airphone.Radio(),notify);notify('pair','Ready to pair')
                except ConnectionError:pass
            if manager:
                try:manager.poll()
                except Exception as e:manager.disconnect(str(e))
            if now>=next_poll:
                next_poll=now+1
                qmp('qom-get',dict(path='/machine/w120l-hw',property='state'))
                if mode=='save':save_key(bond)
                with open('serial.log','rb') as log:
                    log.seek(max(0,os.fstat(log.fileno()).st_size-8192))
                    if disk.restarting(log.read()):
                        restart=True;bond[20]=1;closing=now+20
        if vm.wait(timeout=15):raise RuntimeError('Emulator stopped with code '+str(vm.returncode))
        return restart
    finally:
        if manager:manager.close()
        if vm.poll() is None:vm.terminate();vm.wait()
def save_key(bond):
    key=Path('save/phone.bin')
    if key.exists() and key.read_bytes()==bond[:20]:return
    tmp=key.with_suffix('.new');tmp.write_bytes(bond[:20]);tmp.replace(key)
def run():
    Path('tmp').mkdir(exist_ok=True)
    with open('tmp/lock','a+b') as lock,mapping('tmp/bond',32) as bond:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        bond[:]=bytes(32)
        base=Path('stock/emmc.img' if mode=='stock' else 'stock/native-bt.qcow2')
        saved=mode=='save'
        image=Path('save/watch.qcow2' if saved else 'tmp/watch.qcow2')
        image.parent.mkdir(exist_ok=True)
        reset=sys.argv[2] if len(sys.argv)>2 else 'none'
        if saved and reset in ('factory','modified'):
            # Under the same exclusive lock as the VM. Create the replacement
            # first and commit it atomically, never writing to any base image.
            fresh=image.with_name('new.qcow2')
            disk.make_snapshot(fresh,Path('stock/emmc.img') if reset=='factory' else base)
            Path('save/phone.bin').unlink(missing_ok=True)
            fresh.replace(image)
        elif not saved or not image.exists():disk.make_snapshot(image,base)
        elif Path('save/phone.bin').exists():bond[:20]=Path('save/phone.bin').read_bytes()
        try:
            while run_vm(image,bond):notify('status','Restarting watch');time.sleep(.7)
        finally:
            if saved:save_key(bond)
            else:image.unlink(missing_ok=True)
            for name in ['tmp/radio','tmp/bond']:Path(name).unlink(missing_ok=True)
try:run()
except Exception as e:
    emit('error',str(e));traceback.print_exc();sys.exit(1)
