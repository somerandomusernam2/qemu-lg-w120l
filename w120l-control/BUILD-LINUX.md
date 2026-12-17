# Building the Linux W120L release

Build on a Linux x86_64 or AArch64 host. Both hosts emulate the same 32-bit ARM watch. The source is shared with the Windows release in ../qemu. The Linux control panel and Bluetooth companion are Python programs under linux/ and require no compilation.

For a native build on Debian 12 use build-essential, python3, python3-venv, python3-tk, meson, ninja-build, pkg-config, libglib2.0-dev, libpixman-1-dev, zlib1g-dev, libfdt-dev and libsdl2-dev. Use the packaged QEMU tree, including its keycodemapdb subproject. From the directory containing qemu/ and w120l-control/ run

```sh
set -eu
case "$(uname -m)" in
    x86_64) arch=amd64 ;;
    aarch64) arch=aarch64 ;;
    *) exit 1 ;;
esac
mkdir -p "build-$arch"
cd "build-$arch"
bash ../qemu/configure --target-list=arm-softmmu --without-default-features \
  --enable-system --enable-tcg --enable-sdl --enable-pixman --enable-fdt=system \
  --disable-download --disable-werror --disable-debug-info --disable-docs \
  --disable-tools --disable-user --disable-guest-agent --disable-plugins
ninja qemu-system-arm
./qemu-system-arm -machine help | grep lg-w120l
dest="../../release/linux-$arch"
mkdir -p "$dest"
install -m 755 qemu-system-arm "$dest/"
cp -R ../w120l-control/linux/. "$dest/"
chmod +x "$dest"/*.sh
cp ../qemu/COPYING ../qemu/COPYING.LIB "$dest/"
```

For a new directory copy the firmware files zImage, dt_emu.dtb and stock/ from a verified W120L release. No conversion or system patches are needed. Do not include save/, tmp/ or serial logs. Regenerate SHA256SUMS.txt for a rebuilt binary. The packaged builds were cross-compiled with Zig 0.13.0 and Debian 12 libraries. The native instructions above avoid Windows-specific build path and symbolic link handling.

The launcher makes a private tmp/ directory in the writable release folder. It maps the radio queue and the restart session through two owner-only files. The watch and manager exchange the same radio packets as the Windows build. Run only one instance per user and keep the QMP port on loopback.
