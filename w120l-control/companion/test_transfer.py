"""Offline native protocol regressions. No watch or service access."""
from pathlib import Path
from tempfile import TemporaryDirectory
import io,json,tarfile,unittest,zlib
import lgtransfer as t
from lgwire import parse,one,pb
from lgpackage import pack
import offline_apps as apps

class LG:
    connected=True
    def send(self,kind,key,value):
        self.kind=kind
        self.sent=parse(value)

class Tests(unittest.TestCase):
    def setUp(self):
        self.logs=[]
        self.lg=LG()
        self.tr=t.Transfer(self.lg,self.logs.append)
    def reply(self,**kw):
        self.tr.receive(0,parse(t.intent('callback','watch',{t.WM+'ID':str(self.tr.token),
            t.WM+'RETURN':True,t.WM+'RESPONSE':json.dumps(dict(returnValue=True,**kw))})))
    def ack(self,i=1,status='ACK_RESULT_OK'):
        self.tr.receive(8,parse(pb((1,self.tr.token),(2,i),(3,status))))
    def event(self,name):
        self.tr.receive(0,parse(t.intent(t.WATCH+'WATCH_COMMON_ACTION','watch',
            {'action':'com.lge.WatchManager.intent.action.'+name})))
    def test_contacts(self):
        with TemporaryDirectory() as tmp:
            p=Path(tmp)/'contacts.csv'
            p.write_text('name,phone,email\n홍 길동,+12345,a@example.org\n',encoding='utf8')
            rows=t.load_contacts(p)
        self.tr.start(self.tr.contacts(rows*16))
        self.reply(status='STARTED')
        for n in (15,1):
            values=t.extras(self.lg.sent)
            body=json.loads(values[t.WM+'PARAMETERS'])
            self.assertEqual(len(body['contactObjects']),n)
            self.assertEqual(body['contactObjects'][0]['phoneNumbers'][0]['value'],'+12345')
            self.reply(result=dict(result=dict(results=[dict(id=str(i)) for i in range(n)])))
        self.assertIn('16 contacts',self.logs[-1])
    def test_calendar(self):
        data,n=t.calendar_bytes(b'BEGIN:VCALENDAR\nVERSION:2.0\nBEGIN:VEVENT\nDTSTART:20261217T170000Z\nSUMMARY:Test\nEND:VEVENT\nEND:VCALENDAR')
        self.assertEqual(n,1)
        self.assertIn(b'DTSTART:20261218T020000',data)
        self.tr.start(self.tr.calendar(data))
        self.reply(status='STARTED')
        self.assertEqual(self.lg.kind,0)
        self.event('DELETE_EVENTS_COMPLETE')
        self.assertEqual(one(self.lg.sent,4),data)
        self.ack()
        self.reply(results='ADDED')
        self.assertIsNotNone(self.tr.job)
        self.event('COPY_EVENTS_COMPLETE')
        self.assertIsNone(self.tr.job)
        with self.assertRaises(ValueError):t.calendar_bytes(b'BEGIN:VCALENDAR\nEND:VCALENDAR')
    def test_media(self):
        body=b'ab'*200000
        self.tr.start(self.tr.media('song.wav',body))
        self.assertEqual(len(one(self.lg.sent,4)),t.CHUNK)
        self.ack(2)
        self.assertEqual(one(self.lg.sent,3),1)
        self.ack()
        self.assertEqual(one(self.lg.sent,6),zlib.crc32(body))
        self.ack(2)
        self.assertIsNone(self.tr.job)
        self.tr.start(self.tr.media('song.wav',body))
        self.ack(1,'ACK_RESULT_ERROR_DATA')
        self.assertIn('stopped',self.logs[-1])
    def test_install(self):
        data=b'original signed package bytes'
        self.tr.start(self.tr.install('local.w120l.counter',data))
        self.assertEqual(one(self.lg.sent,4),data)
        self.ack()
        self.reply()
        self.assertIsNotNone(self.tr.job)
        self.tr.receive(0,parse(t.intent('status','watch',{'appId':'local.w120l.counter',
            'status':'install failed: signature check error',t.WM+'ORIGINATING_APP_ID':t.STORE})))
        self.assertIn('signature check error',self.logs[-1])
        self.tr.start(self.tr.install('local.w120l.counter',data,True))
        self.reply(enabled=False)
        self.assertIn('Developer mode',self.logs[-1])
    def test_package(self):
        ident,files=apps.package(Path(__file__).with_name('Counter.zip'))
        data=pack(ident,files)
        self.assertTrue(data.startswith(b'!<arch>\n'))
        with TemporaryDirectory() as tmp:
            path=Path(tmp)/'test.ipk'
            path.write_bytes(data)
            self.assertEqual(apps.package(path),(ident,files))
        i=data.index(b'data.tar.gz/')+60
        with tarfile.open(fileobj=io.BytesIO(data[i:]),mode='r:gz') as tar:
            self.assertTrue(tar.getmember('./usr/palm/applications/'+ident).isdir())
    def test_timeout(self):
        self.tr.start(self.tr.media('a.png',b'123'))
        self.tr.deadline=0
        self.tr.tick()
        self.assertIsNone(self.tr.job)
        self.assertIn('timed out',self.logs[-1])

if __name__=='__main__':unittest.main()
