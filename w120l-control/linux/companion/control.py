"""Linux controls for the W120L board. Only the local QMP console is used."""
import json, socket, subprocess, sys
from pathlib import Path
import tkinter as tk
from tkinter import ttk, messagebox

root = tk.Tk()
root.title('W120L Control')
root.geometry('630x645')
root.minsize(580,600)
status = tk.StringVar(value='Waiting for watch')
live = tk.StringVar()
ttk.Label(root,textvariable=status,padding=10).pack(anchor='w')
tabs = ttk.Notebook(root)
tabs.pack(expand=True,fill='both',padx=10,pady=4)
ttk.Label(root,textvariable=live,padding=10).pack(anchor='w')
sock = None
stream = None
manager = None
fields = {}
path = '/machine/w120l-hw'

def rpc(name, **params):
    global sock, stream
    if sock is None:
        sock = socket.create_connection(('127.0.0.1',4444),timeout=.7)
        stream = sock.makefile('rb')
        if 'QMP' not in json.loads(stream.readline()):
            raise OSError('Invalid QMP greeting')
        rpc('qmp_capabilities')
    sock.sendall(json.dumps(dict(execute=name,arguments=params)).encode()+b'\n')
    while True:
        line = stream.readline()
        if not line:
            raise ConnectionError('Watch closed')
        reply = json.loads(line)
        if 'error' in reply:
            raise ValueError(reply['error']['desc'])
        if 'return' in reply:
            return reply['return']

def disconnect():
    global sock, stream
    if stream: stream.close()
    if sock: sock.close()
    sock = stream = None
    status.set('Waiting for watch')

def send(name,**args):
    try:
        rpc(name,**args)
    except (OSError,ValueError) as e:
        disconnect()
        messagebox.showerror('W120L',str(e))

def command(text):
    send('qom-set',path=path,property='cmd',value=text)

def refresh(fill=False):
    try:
        fill = fill or sock is None
        data = json.loads(rpc('qom-get',path=path,property='state'))
        status.set('Connected   •   {}% battery     {}     {}     {}/5 bars'.format(
            data['battery'][0],data['carrier'],data['net_type'],data['bars']))
        live.set('Call   {}   {}       Heart rate   {} bpm       Steps   {}'.format(
            data['call_state'],data['call_number'],data['heart_rate'],data['steps']))
        if fill:
            for name,var in fields.items():
                if name in data:
                    v=data[name]
                    var.set(','.join(map(str,v)) if isinstance(v,list) else str(v))
    except (OSError,KeyError,ValueError):
        disconnect()

def poll():
    refresh()
    root.after(1000,poll)

def panel(title):
    frame=ttk.Frame(tabs,padding=12)
    tabs.add(frame,text=title)
    frame.columnconfigure(1,weight=1)
    return frame

def field(parent,i,label,key,value=''):
    ttk.Label(parent,text=label).grid(row=i,column=0,sticky='w',padx=5,pady=2)
    fields[key]=var=tk.StringVar(value=value)
    ttk.Entry(parent,textvariable=var).grid(row=i,column=1,sticky='ew',padx=5)
    return var

def clean(var):
    return var.get().replace(';',' ').replace('|',' ').replace('\n',' ')

def settings(title,names):
    frame=panel(title)
    for i,key in enumerate(names):
        field(frame,i,{'battery':'Battery   %, charging, °C, mV','gps':'GPS   lat, lon, alt, speed, fix',
                       'orient':'Orientation   azimuth, pitch, roll'}.get(key,key.replace('_',' ').title()),key)
    def apply():
        command(';'.join(k+'='+clean(fields[k]) for k in names if fields[k].get()))
    ttk.Button(frame,text='Read watch',command=lambda:refresh(True)).grid(row=len(names),column=0,pady=10)
    ttk.Button(frame,text='Apply changes',command=apply).grid(row=len(names),column=1)

def key(code,down):
    send('input-send-event',events=[dict(type='key',data=dict(down=down,key=dict(type='qcode',data=code)))])

def companion():
    global manager
    if manager is None or manager.poll() is not None:
        manager=subprocess.Popen([sys.executable,'-B',str(Path(__file__).with_name('manager.pyw'))])

home=panel('Watch')
for i,title in enumerate(['Top   •   Quick settings','Middle   •   Power / Home / Apps','Bottom   •   Back'],1):
    button=ttk.Button(home,text=title,padding=12)
    button.pack(fill='x',pady=5)
    button.bind('<ButtonPress-1>',lambda event,c=str(i):key(c,True))
    button.bind('<ButtonRelease-1>',lambda event,c=str(i):key(c,False))
ttk.Button(home,text='Wake gesture',command=lambda:command('wake_gesture=1')).pack(fill='x',pady=8)
ttk.Separator(home).pack(fill='x',pady=12)
ttk.Button(home,text='Open Bluetooth companion',padding=10,command=companion).pack(fill='x')
ttk.Label(home,text='Pair the watch, sync contacts and calendars, install apps and transfer media.',wraplength=490).pack(pady=12)
calls=panel('Calls and SMS')
phone=field(calls,0,'Phone number','phone','+15550102')
caller=field(calls,1,'Caller name','caller','Alex')
ttk.Button(calls,text='Incoming call',command=lambda:command('call_incoming='+clean(phone)+'|'+clean(caller))).grid(row=2,column=1,pady=12)
for i,action in enumerate(['answer','hold','resume','hangup'],3):
    ttk.Button(calls,text=action.title(),command=lambda a=action:command('call_'+a+'=1')).grid(row=i,column=1,sticky='ew',pady=3)
sms=field(calls,7,'Message','message','Hello from W120L')
ttk.Button(calls,text='Send SMS',command=lambda:command('sms='+clean(phone)+'|'+clean(sms))).grid(row=8,column=1,pady=12)
settings('Sensors','battery accel gyro mag orient heart_rate steps ppg_raw ppg_touch on_wrist pressure light prox temp humidity gps'.split())
settings('Radio and SIM','radio_power data sim reg net_type bars rssi rsrp carrier mcc mnc imei imsi iccid own_number'.split())
poll()
root.mainloop()
