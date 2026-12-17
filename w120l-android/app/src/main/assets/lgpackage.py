import io, json, re, tarfile
def pack(ident,parts):
    info=json.loads(parts['appinfo.json'].decode('utf-8-sig'))
    version=info['version']
    if not re.fullmatch('[0-9]+[.][0-9]+[.][0-9]+',version):raise ValueError('Use a numeric three-part app version')
    def tgz(files):
        b=io.BytesIO()
        with tarfile.open(fileobj=b,mode='w:gz',format=tarfile.GNU_FORMAT) as tar:
            dirs=set()
            for path in files:
                parts=path.split('/')[:-1]
                for end in range(1,len(parts)+1):
                    dirname='/'.join(parts[:end])
                    if dirname in dirs:continue
                    dirs.add(dirname)
                    entry=tarfile.TarInfo('./'+dirname+'/')
                    entry.type=tarfile.DIRTYPE
                    entry.mode=0o755
                    tar.addfile(entry)
            for name,data in files.items():
                t=tarfile.TarInfo('./'+name)
                t.size=len(data)
                t.mode=0o644
                tar.addfile(t,io.BytesIO(data))
        return b.getvalue()
    control=f'Package: {ident}\nVersion: {version}\nArchitecture: all\nMaintainer: Local\nDescription: Offline watch app\nSection: misc\nPriority: optional\n'
    data={'usr/palm/applications/'+ident+'/'+k:v for k,v in parts.items()}
    data['usr/palm/packages/'+ident+'/packageinfo.json']=json.dumps(dict(id=ident,version=version,app=ident,vendor='Local',type='web')).encode()

    archive=bytearray(b'!<arch>\n')
    for name,content in [('debian-binary',b'2.0\n'),('control.tar.gz',tgz({'control':control.encode()})),('data.tar.gz',tgz(data))]:
        archive.extend(f'{name+"/":16}{0:<12}{0:<6}{0:<6}{"100644":8}{len(content):<10}`\n'.encode())
        archive.extend(content)
        if len(content)%2:archive.extend(b'\n')
    return bytes(archive)

