# W120L Windows control and launcher sources

The native x64 control panel is w120l-control.c. The companion folder contains the offline Bluetooth phone, native transfer protocol, Tk window, session launcher and tests. All three launchers use LG's original watch services. No guest-side companion client is needed.

## Build the Windows tools

Use 64-bit CPython 3.12 with Tk, Windows PowerShell or PowerShell 7 and MSYS2 UCRT64 GCC. From this folder, put the UCRT64 bin directory on PATH and run `./build.ps1`. The optional -Output and -Python arguments select the staging folder and Python interpreter. The script builds the control panel, launchers and isolated Python runtime from installed files. The runtime omits third-party Python packages and uses python312._pth.

## Build the emulator

The adjacent qemu directory contains the complete QEMU 8.2.2 source used for this release. The W120L board and devices are under hw/arm/msm8226.c, hw/arm/msm_*.inc and hw/arm/msm_a3xx.c. Machine registration and build configuration are already integrated. Use the MSYS2 MINGW64 shell with GCC, Python, Meson, Ninja, pkg-config, GLib, pixman, zlib and SDL2 development files. From the qemu source root, run the same configure options used for the packaged binary.

```sh
mkdir -p bld
cd bld
../configure --target-list=arm-softmmu --enable-sdl --disable-docs --disable-werror --disable-tools --disable-guest-agent --disable-user --disable-vnc --disable-gtk --disable-opengl --disable-slirp --disable-plugins --disable-bzip2 --disable-lzo --disable-snappy --disable-capstone
ninja qemu-system-arm.exe
```

Stage qemu-system-arm.exe and its matching Windows DLLs alongside w120l-control.exe. Keep the original zImage, external dt_emu.dtb, licenses, README and stock directory from release/win64. Keep save and tmp out of distributions. When rebuilding with different libraries, update the DLLs and corresponding licenses. Use a writable folder on a filesystem that supports a 4 GiB file.

## Tests

Run the following from this source directory with GCC on PATH. The last two tests read the packaged firmware. Set W120L_EMMC to the full path of emmc.img if the release folder is elsewhere. The controller replay generates a small C harness and executable in the working directory.

```powershell
python -B companion/test_lgwire.py
python -B companion/test_transfer.py
python -B companion/bt_replay.py
python -B companion/verify_catalog.py
```

The optional English and catalog builders create new files only. Use a separate scratch folder with its own copy of emmc.img. Run english.py with that directory as its argument, set W120L_EMMC to the scratch emmc.img, then run catalog_layer.py with a new native-bt.qcow2 output path beside english.qcow2. Keep original images intact. The default launcher uses neither preset.

The control protocol is QMP on loopback port 4444. The radio uses a local Windows memory section for ACL traffic. A second session-specific memory section preserves the simulated bond across guest restarts. Save mode serializes only the virtual phone bond into save/phone.bin. The guest stores its data in save/watch.qcow2. Do not distribute personal saves or logs.

