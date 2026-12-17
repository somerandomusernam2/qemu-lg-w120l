"""Native LG Bluetooth panel for W120L Control."""
import os, sys, time, json
from pathlib import Path
runtime=Path(sys.executable).parent/'tcl'
if (runtime/'tk8.6').exists():
    os.environ['TCL_LIBRARY']=str(runtime/'tcl8.6')
    os.environ['TK_LIBRARY']=str(runtime/'tk8.6')
import tkinter as tk
from tkinter import filedialog,messagebox
import offline_apps as apps
import airphone

BG,RAIL,CARD,FG,DIM,ACC='#111b25','#0b131d','#213243','#eff6ff','#9fb5c9','#69e0c4'
FONT='DejaVu Sans'
def label(parent,text='',size=10,color=FG,bold=False,**kw):
    w=tk.Label(parent,text=text,fg=color,bg=parent['bg'],font=(FONT,size,'bold' if bold else 'normal'),anchor='w',justify='left',**kw)
    w.pack(fill='x',pady=3)
    return w
def row(parent):
    frame=tk.Frame(parent,bg=parent['bg'])
    frame.pack(fill='x',pady=5)
    return frame
def buttons(parent,*pairs):
    f=row(parent)
    for title,fn in pairs:
        tk.Button(f,text=title,command=fn,relief='flat',bg=CARD,fg=FG,activebackground=ACC,activeforeground=RAIL,bd=0,font=(FONT,10),cursor='hand2',padx=13,pady=7).pack(side='left',padx=(0,6))
def console(f):
    box=tk.Text(f,height=4,wrap='word',relief='flat',bg=RAIL,fg=FG,insertbackground=ACC,padx=12,pady=10,font=('Consolas',10),state='disabled')
    box.pack(fill='both',expand=True,pady=8)
    def show(obj):
        box.configure(state='normal')
        box.delete('1.0','end')
        box.insert('end',obj if isinstance(obj,str) else json.dumps(obj,indent=2,ensure_ascii=False))
        box.configure(state='disabled')
    return show
class BluetoothManager:
    def __init__(self,root,radio):
        import airphone
        self.air=airphone
        self.root=root
        self.r=radio
        self.link=None
        self.active=False
        self.last=None
        self.beat=radio[11]
        self.alive=time.monotonic()
        root.title('W120L | Offline Watch Manager')
        root.configure(bg=BG)
        root.geometry('700x660')
        f=tk.Frame(root,bg=BG,padx=22,pady=16)
        f.pack(fill='both',expand=True)
        label(f,'LG Watch Manager',18,FG,True)
        label(f,'On the watch, open Find my phone. Confirm, choose Connect and tap the arrow. When the watch is connecting, press Connect here. Check the number on both screens and accept on the watch.',10,DIM,wraplength=615)
        buttons(f,('Connect',self.connect),('Disconnect',self.disconnect),('Developer mode…',self.dev_mode))
        self.status=label(f,'Ready to pair',12,ACC,True,wraplength=620)
        buttons(f,*[(what,lambda w=what:self.choose(w)) for what in
                    ('Contacts','Calendar','Install app','Send media')])
        self.progress=label(f,'Contacts use CSV with name,phone,email columns. Calendar uses ICS or VCS.',10,FG,wraplength=630)
        label(f,'Watch properties received over Bluetooth',10,DIM)
        self.show=console(f)
        root.protocol('WM_DELETE_WINDOW',self.close)
        self.tick()

    def dev_mode(self):
        if not self.link or not self.link.lg.connected or self.transfer.job:
            self.progress.config(text='Connect the watch and finish pending transfers first.')
            return
        mode=messagebox.askyesnocancel('Watch Developer mode',
            'Enable Developer mode for local ZIP apps? This changes the current watch, allows unsigned apps and restarts the watch. Save mode retains the setting. Reopen Companion after restart.\n\nYes enables it. No disables it. Cancel keeps your current setting.',
            default='cancel',parent=self.root)
        if mode is not None and self.link and self.link.lg.connected:
            self.begin(self.transfer.developer_mode(mode))

    def begin(self,job):
        if not self.link or not self.link.lg.connected:raise ValueError('Connect the watch first.')
        self.transfer.start(job)

    def choose(self,what):
        from lgtransfer import load_contacts,calendar_bytes
        filters={'Contacts':'*.csv','Calendar':'*.ics *.vcs','Install app':'*.zip *.ipk',
                 'Send media':'*.mp3 *.wav *.m4a *.aac *.ogg *.jpg *.jpeg *.png *.mp4'}
        if not self.link or not self.link.lg.connected:
            self.progress.config(text='Connect the watch first.')
            return
        if self.transfer.job:
            self.progress.config(text='Wait for the current transfer to finish.')
            return
        file=filedialog.askopenfilename(parent=self.root,title=what,filetypes=[(what,filters[what])])
        if not file:return
        try:
            path=Path(file)
            if not 0<path.stat().st_size<=32*1024*1024:raise ValueError('Choose a nonempty file up to 32 MiB.')
            if what=='Contacts':
                contacts=load_contacts(path)
                if messagebox.askyesno(what,f'Add {len(contacts)} contacts to the watch? Repeating an import can create duplicates.'):
                    self.begin(self.transfer.contacts(contacts))
            elif what=='Calendar':
                data,count=calendar_bytes(path.read_bytes())
                if messagebox.askyesno(what,f'LG clears all watch calendar events before importing {count} events. A failed transfer could leave the calendar empty. Replace the watch calendar?',default='no'):
                    self.begin(self.transfer.calendar(data))
            elif what=='Install app':
                from lgpackage import pack
                ident,parts=apps.package(path)
                local=path.suffix.lower()=='.zip'
                if not local and path.suffix.lower()!='.ipk':raise ValueError('Choose an IPK or ZIP.')
                data=pack(ident,parts) if local else path.read_bytes()
                note='This ZIP requires Developer mode on the watch.' if local else 'LG will check the IPK signature.'
                if messagebox.askyesno(what,f'Install {ident}? {note} Only install trusted apps.',default='no'):
                    self.begin(self.transfer.install(ident,data,local))
            else:
                self.begin(self.transfer.media(path.name,path.read_bytes()))
        except Exception as e:
            self.progress.config(text=str(e))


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
        self.root.destroy()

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

    def tick(self):
        if self.beat!=self.r[11]:
            self.beat=self.r[11]
            self.alive=time.monotonic()
        if self.r[15] or time.monotonic()-self.alive>15:
            self.close()
            return
        try:self.poll()
        except (BufferError,ValueError,IndexError,KeyError,TypeError) as e:self.disconnect(str(e))
        self.root.after(25,self.tick)



if __name__=='__main__':
    root=tk.Tk()
    root.withdraw()
    try:
        radio=airphone.Radio()
    except ConnectionError as exc:
        messagebox.showinfo('W120L Control', str(exc))
        root.destroy()
    else:
        panel=BluetoothManager(root,radio)
        if '--check' in sys.argv:
            root.update()
            panel.close()
        else:
            root.deiconify()
            root.mainloop()
