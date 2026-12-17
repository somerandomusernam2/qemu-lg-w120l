# LG Watch Urbane LTE (W120L) emulator

Based on QEMU, made with Gemini 4 Neon and GPT 6.3 Astra. Emulates an original system image from version V10i ([original](https://archive.org/download/w-120-l-10i-00/W120L10i_00.kdz)). The system is LG Wearable Platform based on WebOS.

Compatible with Windows, Linux x64x Linux ARM64 and Android.

run-stock starts a fully stock unmodified eMMC image. run-modified starts a slightly modified eMMC image with English language, bypassed setup and app installation unlock. run-save runs a moidfied image with a saved eMMC image (the rest start a temporary discarded image).

The boot might take up to 20 minutes (usually up to 8 minutes in my testing howe) during which the screen will be mostly black with the boot animation appearing for a second. Wait and do not panic
