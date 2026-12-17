"""Local webOS packages, no store access. Never execute installer scripts."""
from pathlib import Path
import json,io,tarfile,zipfile,re,struct,zlib,stat,time,copy
MAX=32*1024*1024

def app_id(name):
    if not re.fullmatch(r'[a-z][a-z0-9-]*(?:\.[a-z0-9-]+){2,}',name) or name.startswith(('com.lge.','com.palm.','com.webos.')):
        raise ValueError('Choose a third-party web app with a valid reverse-domain ID.')
    return name

def files(path):
    path=Path(path)
    if path.stat().st_size>MAX:raise ValueError('Package exceeds 32 MiB')
    if zipfile.is_zipfile(path):
        with zipfile.ZipFile(path) as z:
            for f in z.infolist():
                if f.is_dir():continue
                if stat.S_ISLNK(f.external_attr>>16) or f.file_size>MAX:
                    raise ValueError('Unsupported entry')
                yield f.filename,z.read(f)
        return
    raw=path.read_bytes()
    if raw.startswith(b'!<arch>\n'):
        i=8
        while i+60<=len(raw):
            h=raw[i:i+60];n=int(h[48:58])
            if n<=0 or i+60+n>len(raw):raise ValueError('Invalid IPK archive')
            if h.startswith(b'data.tar'):
                raw=raw[i+60:i+60+n];break
            i+=60+n+(n&1)
    else:
        with tarfile.open(fileobj=io.BytesIO(raw)) as t:
            data=next((f for f in t if Path(f.name).name.startswith('data.tar') and f.isfile()),None)
            if data:
                if data.size>MAX: raise ValueError('IPK data exceeds limit')
                raw=t.extractfile(data).read()
    with tarfile.open(fileobj=io.BytesIO(raw)) as t:
        for f in t:
            if f.isdir():continue
            if not f.isfile() or f.size>MAX:raise ValueError('Unsupported archive entry')
            name=f.name
            while name.startswith('./'):name=name[2:]
            yield name,t.extractfile(f).read()

def package(path):
    items={}
    total=0
    for name,data in files(path):
        total+=len(data)
        if len(items)>=750 or total>MAX:raise ValueError('App exceeds 750 files or 32 MiB')
        if name.startswith('/') or '\\' in name or '..' in name or name in items:raise ValueError('Unsafe or duplicate path')
        items[name]=data
    keys=[s for s in items if s.split('/')[-1]=='appinfo.json' and 'resources' not in s.split('/')]
    if len(keys)!=1:raise ValueError('Expected a single webOS appinfo.json. Android APKs are not watch apps.')
    root=keys[0][:-12]
    meta=json.loads(items[keys[0]].decode('utf-8-sig'))
    ident=app_id(meta['id'])
    if meta.get('type')!='web' or not meta.get('title') or not meta.get('version'):raise ValueError('Only webOS web applications are supported.')
    parts={k[len(root):]:v for k,v in items.items() if k.startswith(root)}
    if meta.get('main','index.html').removeprefix('./') not in parts: raise ValueError('Missing local web application entry point')
    for name in parts:
        if not re.fullmatch('[A-Za-z0-9_@ ()./-]+',name) or any(p.startswith('.') or not p for p in name.split('/')) or len(name)+len(ident)>217:
            raise ValueError('Unsupported file name '+name)
    meta['checkUpdateOnLaunch']=False
    parts['appinfo.json']=json.dumps(meta,ensure_ascii=False).encode()
    return ident,parts

