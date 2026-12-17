"""Build an isolated, offline 64-bit CPython runtime from an installed 3.12."""
from pathlib import Path
import sys, shutil, zipfile, struct

if sys.version_info[:2] != (3,12) or struct.calcsize('P') != 8 or sys.platform != 'win32':
    raise SystemExit('Use 64-bit CPython 3.12 for Windows with Tcl/Tk installed.')
src=Path(sys.base_prefix)
dest=Path(sys.argv[1]).resolve()/'runtime'
dest.mkdir(exist_ok=True)
for file in ('python.exe','pythonw.exe','python312.dll','python3.dll','vcruntime140.dll','vcruntime140_1.dll','LICENSE.txt'):
    shutil.copy2(src/file,dest/file)
for file in ('_tkinter.pyd','_bz2.pyd','_lzma.pyd','_ctypes.pyd','_decimal.pyd','_queue.pyd',
             'unicodedata.pyd','select.pyd','_socket.pyd','_uuid.pyd','libffi-8.dll','tcl86t.dll','tk86t.dll','zlib1.dll'):
    shutil.copy2(src/'DLLs'/file,dest/file)
for folder in ('tcl8','tcl8.6','tk8.6'):
    shutil.copytree(src/'tcl'/folder,dest/'tcl'/folder,dirs_exist_ok=True)
import io
buf=io.BytesIO()
with zipfile.ZipFile(buf,'w',zipfile.ZIP_DEFLATED) as z:
    for f in (src/'Lib').glob('*.py'):
        z.write(f,f.name)
    for folder in ('collections','concurrent','ctypes','email','encodings','html','http','importlib','json',
                   'logging','re','tkinter','unittest','urllib','xml','zipfile','tomllib'):
        for f in (src/'Lib'/folder).rglob('*.py'):
            if 'test' not in f.parts:z.write(f,f.relative_to(src/'Lib').as_posix())
(dest/'python312.zip').write_bytes(buf.getvalue())
(dest/'python312._pth').write_text('python312.zip\n.\n../companion\n',encoding='ascii')


