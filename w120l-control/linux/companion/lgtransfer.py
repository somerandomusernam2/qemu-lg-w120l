"""LG ServiceBridge and file envelopes for the offline W120L phone."""
import json, time, zlib
from lgwire import pb, parse, field, one

WM='com.lge.wman.KEY_'
WATCH='com.lge.watch.'
COPY='com.lge.service.copycontact/'
CONTACT='com.lge.copycontact'
CALENDAR='com.lge.copyevents'
STORE='com.lge.watchstore'
MEDIA='com.lge.wmanclients.sendmediafile'
CHUNK=307200

def text(value):
    return value.decode('utf8','replace') if isinstance(value,bytes) else value

def extras(intent):
    result={}
    for index in (112,123,125,128):
        for entry in intent.get(index,[]):
            e=parse(entry)
            result[text(one(e,1))]=text(one(e,2))
    return result

def intent(action,package,values,component=2):
    data=pb((1,component),(2,action),(17,package))
    for name,value in values.items():
        key=112 if type(value)==bool else 123 if type(value)==int else 128
        data+=field(key,pb((1,name),(2,value)))
    return data

def request(token,package,service,params,name=None,param=None):
    args={WM+'SERVICE':service,WM+'PARAMETERS':json.dumps(params,separators=(',',':'),ensure_ascii=False),
          WM+'ID':str(token),WM+'ORIGINATING_APP_ID':package}
    if name:
        args.update({WM+'JSON_FILE_URI':param,WM+'ACTION':'com.lge.wman.ACTION_LSCALL',
                     WATCH+'KEY_FILE_URI':'file:///'+name})
    data=intent(WATCH+'luna.send.'+('file' if name else 'message'),package,args,1 if name else 2)
    callback=intent(WATCH+'WATCH_RESULT_LUNA_CALLBACK_ACTION',package,{WM+'ID':str(token)})
    return data+field(103,callback)

def file_packet(token,destination,body,message,index=1,checksum=0):
    total=max(1,(len(body)+CHUNK-1)//CHUNK)
    chunk=body[(index-1)*CHUNK:index*CHUNK]
    checksum=zlib.crc32(chunk,checksum)
    return pb((1,token),(2,total),(3,index),(4,chunk),(5,destination),
              (6,checksum),(7,message)),checksum


def contact(name,phone,email=''):
    name,phone,email=(x.strip() for x in (name,phone,email))
    if not name or not phone:raise ValueError('Enter a name and phone number.')
    if max(map(len,(name,phone,email)))>250:raise ValueError('Contact field exceeds 250 characters.')
    first,_,last=name.partition(' ')
    return dict(name=dict(givenName=first,familyName=last),
                phoneNumbers=[dict(value=phone,type='type_mobile',primary=True)],
                emails=[dict(type='type_home',value=email,primary=True)] if email else [])

def load_contacts(path):
    import csv
    with path.open(encoding='utf-8-sig',newline='') as stream:
        rows=csv.DictReader(stream)
        if not {'name','phone'}.issubset(rows.fieldnames or []):
            raise ValueError('CSV needs name,phone headers. The email column is optional.')
        contacts=[]
        for row in rows:
            if len(contacts)>=500:raise ValueError('Select up to 500 contacts.')
            contacts.append(contact(row.get('name') or '',row.get('phone') or '',row.get('email') or ''))
        if not contacts:raise ValueError('No contacts in this file.')
        return contacts

def calendar_bytes(data):
    import re
    body=data.decode('utf-8-sig').strip().replace('\r\n','\n').replace('\r','\n')
    if not body.startswith('BEGIN:VCALENDAR\n') or not body.endswith('\nEND:VCALENDAR'):
        raise ValueError('Choose an iCalendar or vCalendar file.')
    events=re.findall(r'^BEGIN:VEVENT\n(.*?)^END:VEVENT$',body,re.M|re.S)
    if not events or len(events)!=body.count('BEGIN:VEVENT') or len(events)!=body.count('END:VEVENT'):
        raise ValueError('Calendar must contain complete VEVENT records.')
    if any(not re.search(r'^DTSTART[;:]',e,re.M) for e in events):
        raise ValueError('Each event needs a start date.')
    if re.search(r'^(?:URL|ATTACH|TZURL)[;:]',body,re.I|re.M):
        raise ValueError('Remove URL and attachment fields for offline import.')
    # W120L's calendar importer treats UTC event times as local wall time.
    # Convert explicitly for the W120L10i English preset (Asia/Seoul).
    import datetime as dt
    def wall(match):
        value=dt.datetime.strptime(match[2],'%Y%m%dT%H%M%S')
        return match[1]+':'+(value+dt.timedelta(hours=9)).strftime('%Y%m%dT%H%M%S')
    body=re.sub(r'^(DTSTART|DTEND):(\d{8}T\d{6})Z$',wall,body,flags=re.M)
    return (body.replace('\n','\r\n')+'\r\n').encode(),len(events)


class Transfer:
    """One foreground job. A transport ACK alone never completes an import."""
    def __init__(self,lg,report):
        self.lg=lg
        lg.on_message=self.receive
        self.report=report
        self.token=int(time.time()*1000)%2000000000
        self.job=None
        self.deadline=0

    def start(self,job):
        if not self.lg.connected:raise ValueError('Connect the watch first.')
        if self.job:raise ValueError('Wait for the current transfer to finish.')
        self.job=job
        self.advance(None)

    def advance(self,event):
        if self.job is None:return
        try:
            self.deadline=time.monotonic()+240
            self.job.send(event)
        except StopIteration as done:
            self.job=None
            self.report(done.value)
        except (ValueError,RuntimeError,KeyError,TypeError,IndexError,AttributeError) as exc:
            self.job=None
            self.report('Transfer stopped. '+str(exc))

    def tick(self):
        if self.job and time.monotonic()>self.deadline:
            self.job.close()
            self.job=None
            self.report('Watch response timed out. Check the watch before retrying.')

    def receive(self,kind,d):
        if not self.job:return
        if kind==0:
            values=extras(d)
            action=values.get('action',text(one(d,2)))
            if values.get(WM+'ORIGINATING_APP_ID')==STORE and 'appId' in values:
                self.advance(('install',values))
                return
            if str(values.get(WM+'ID',''))==str(self.token):
                self.advance(('reply',values))
            elif isinstance(action,str) and action.startswith('com.lge.WatchManager.intent.action.'):
                self.advance(('event',action.split('.')[-1]))
        elif one(d,1)==self.token:
            self.advance(('file',d))

    def send_file(self,dest,body,message):
        checksum=0
        count=(len(body)+CHUNK-1)//CHUNK
        if not count:raise ValueError('Empty file.')
        for index in range(1,count+1):
            packet,checksum=file_packet(self.token,dest,body,message,index,checksum)
            self.report(f'Sending {dest.split("/")[-1]}   {index} / {count}')
            self.lg.send(7,9,packet)
            while True:
                kind,result=yield
                if kind!='file' or one(result,2)!=index:continue
                status=text(one(result,3))
                if status!='ACK_RESULT_OK':raise RuntimeError(status)
                break


    def call(self,package,uri,params,file=None):
        self.token+=1
        if file:
            dest,param,body=file
            msg=request(self.token,package,uri,params,dest.split('/')[-1],param)
            yield from self.send_file(dest,body,msg)
        else:
            self.lg.send(0,2,request(self.token,package,uri,params))
        while True:
            kind,values=yield
            if kind!='reply':continue
            response=values.get(WM+'RESPONSE','{}')
            if not values.get(WM+'RETURN',True):
                raise RuntimeError(values.get(WM+'ERROR_TEXT') or response or 'Watch rejected request.')
            data=json.loads(response)
            if not isinstance(data,dict):raise RuntimeError('Unexpected LG service reply.')
            if not data.get('returnValue',False):
                raise RuntimeError(data.get('errorText') or 'Watch rejected request.')
            return data

    def contacts(self,records):
        size=15
        if not 1<=len(records)<=500:raise ValueError('Select 1 to 500 contacts.')
        self.report('Starting LG contact import…')
        yield from self.call(CONTACT,'luna://'+COPY+'start',
            dict(numberOfContacts=str(len(records)),numberOfSteps=str((len(records)+size-1)//size)))
        saved=0
        for i in range(0,len(records),size):
            self.report(f'Adding contacts   {saved} / {len(records)}')
            batch=records[i:i+size]
            response=yield from self.call(CONTACT,'palm://'+COPY+'copyContact',dict(contactObjects=batch))
            inner=response.get('result',{}).get('result',{})
            if not isinstance(inner,dict):raise RuntimeError('Invalid contact service reply.')
            saved+=len(inner.get('results',[]))
            if saved!=i+len(batch):
                raise RuntimeError(inner.get('errorText') or f'Only {saved} records confirmed.')
        return f'LG saved {saved} contact'+('s.' if saved!=1 else '.')

    def media(self,name,data):
        if '/' in name or '\\' in name or '..' in name or len(name.encode())>180:
            raise ValueError('Choose a shorter, plain file name.')
        self.token+=1
        if name.rsplit('.',1)[-1].lower() not in ('mp3','wav','m4a','aac','ogg','jpg','jpeg','png','mp4'):
            raise ValueError('Select a music, photo or video file.')
        msg=intent('',MEDIA,{WATCH+'KEY_FILE_URI':'file:///'+name})
        yield from self.send_file('download://'+name,data,msg)
        return 'Watch received '+name


    def calendar(self,data):
        self.report('Waiting for LG to prepare the watch calendar…')
        yield from self.call(CALENDAR,'luna://'+COPY+'startCopyEvent',{})
        while True:
            kind,value=yield
            if kind!='event':continue
            if value=='DELETE_EVENTS_COMPLETE':break
            if value=='STOP_COPY_EVENTS':raise RuntimeError('Calendar preparation canceled.')
        dest=f'system://Calendar/phone-{self.token}.vcs'
        yield from self.call(CALENDAR,'palm://'+COPY+'copyEvent',{},(dest,'fileName',data))
        self.report('Waiting for LG to finish importing events…')
        while True:
            kind,value=yield
            if kind=='event' and value=='COPY_EVENTS_COMPLETE':return 'LG completed calendar import.'
            if kind=='event' and value=='STOP_COPY_EVENTS':raise RuntimeError('Watch canceled calendar import.')

    def install(self,ident,data,local=False):
        if local:
            self.report('Checking watch Developer mode…')
            state=yield from self.call(STORE,'luna://com.palm.service.devmode/getDevMode',{})
            if not state.get('enabled'):
                raise ValueError('Use Developer mode first, then reconnect after the watch restarts.')
        dest=f'system:///{ident}-{self.token}.ipk'
        uri='luna://com.lge.watchstore/installLocalNoVerify' if local else 'luna://com.webos.appInstallService/installInternal'
        yield from self.call(STORE,uri,dict(id=ident,subscribe=True),(dest,'ipkUrl',data))
        self.report('Waiting for the watch installer…')
        while True:
            kind,value=yield
            if kind!='install' or value.get('appId')!=ident:continue
            status=value.get('status','')
            if 'fail' in status.lower():raise RuntimeError(status)
            self.report('Installer — '+status)
            if status.lower() in ('installed','install complete','install success','install completed'):
                return 'Installed '+ident


    def developer_mode(self,enabled):
        # Use the same preference as the Settings app. LG owns the reboot.
        yield from self.call(STORE,'luna://com.lge.settingmanager/setPreference',
                             {'devModeEnable':enabled})
        return 'Setting accepted. After the watch restarts, reopen Companion and reconnect.'

