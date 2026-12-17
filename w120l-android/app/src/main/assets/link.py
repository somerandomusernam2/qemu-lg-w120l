import time,airphone
class Indicator:
    def __init__(self,send):self.send=send
    def config(self,text):self.send(text)
class Link:
    def __init__(self,radio,emit):
        self.r=radio
        self.air=airphone
        self.link=None
        self.active=False
        self.last=None
        self.status=Indicator(lambda t:emit('pair',t))
        self.progress=Indicator(lambda t:emit('transfer',t))
        self.show=lambda obj:emit('properties',obj)
    def connect(self):
        if self.active:return
        if not self.r[1]&6:
            self.status.config(text='Waiting for the watch to enable Bluetooth. Try Connect again.')
            return
        if not self.r[1]&4:
            list(self.r.receive())
            self.r[3]=1
        self.active=True
        self.progress.config(text='Contacts use CSV with name,phone,email columns. Calendar uses ICS or VCS.')
        self.last=None
        self.show('')
        self.start=time.monotonic()

    def disconnect(self,reason='Disconnected'):
        if self.link and self.transfer.job:self.progress.config(text='Transfer interrupted. Check the watch before retrying.')
        if self.active and not self.r[15]:self.r[3]=2
        self.link=None
        self.active=False
        self.status.config(text=reason)

    def close(self):
        self.disconnect()
        self.r.close()


    def poll(self):
        r=self.r
        if not self.active:return
        if self.link and (not r[1]&4 or r[2]!=self.link.epoch):
            self.disconnect('Watch closed the connection. Press Connect to retry.')
            return
        if not r[1]&4:
            if time.monotonic()-self.start>25:self.disconnect('No response. Check the pairing wizard and retry.')
            else:self.status.config(text='Connecting to the watch…')
            return
        if not self.link:
            from lgtransfer import Transfer
            self.link=self.air.Connection(r)
            self.transfer=Transfer(self.link.lg,lambda msg:self.progress.config(text=msg))
            if not r[1]&16:r[3]=3
        c=self.link
        c.pump()
        self.transfer.tick()
        lg=c.lg
        if c.closed:
            self.disconnect('LG closed the Bluetooth channel. Press Connect to retry.')
            return
        if r[12]:msg=f'Confirm {r[12]} on the watch if it matches'
        elif not r[1]&16:msg='Pairing with the watch…'
        elif not c.channel:msg='Looking for LG Watch Manager…'
        elif not c.started:msg='Opening Bluetooth serial channel…'
        elif not lg.sent:msg='Exchanging LG handshake…'
        elif not lg.connected:msg='LG handshake accepted. Exchanging device details…'
        else:msg='Connected to LG Watch Manager'
        self.status.config(text=msg)
        if self.last!=lg.properties:
            self.last=lg.properties.copy()
            self.show({k:v.decode('utf8','replace') if isinstance(v,bytes) else v for k,v in sorted(self.last.items())})

