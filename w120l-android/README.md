# LG W120L emulator for Android

This project targets ARM64 Android 12 or newer (API 31+, 4 KiB pages). It runs the W120L QEMU machine and LG companion on the phone. No network access, host Bluetooth, contacts, SMS or calendar permission is requested. All calls, SMS, radio settings and pairing operations are simulations inside the app.

## Start

W120L.apk is a signed release build with a Material You interface and watch icon that use the system dynamic colors in light and dark mode. Android cannot install it over the debug-signed 1.1 package. Uninstalling 1.1 will erase its private saved watch. The package name is app.w120l.emu. This installs separately from org.w120l.watch and does not migrate or modify its saved watch. Allow at least 6 GiB free for installation, extraction and guest writes. The first launch verifies the SHA-256 of the 4 GiB raw image before renaming the temporary file in private storage. The progress indicator covers extraction. The watch boots automatically. The first guest boot may take several minutes.

The default on every cold start is Saved watch. Temporary mode selections last for the current session. The first boot can show a black screen for several minutes while webOS formats partitions. Keep the app in the foreground.

The top-right selector switches between three sessions.

* **Saved watch** starts from the modified English preset on first use, then resumes your saved disk and simulated phone bond.
* **Stock setup** opens the original setup wizard on a temporary snapshot.
* **Modified** opens a temporary watch with English setup completed and the existing local app catalog change.

On the Watch tab, scroll down to **Reset settings**. Choose **Original factory settings** to erase the saved watch and start the LG wizard on a persistent, unmodified base. Choose **Modified defaults** to start over with English setup completed. Either choice requires confirmation and clears the saved apps, data, settings and Bluetooth bond. Neither alters the firmware assets or another app.

Use Close on the Watch tab before exiting to finish disk writes. Uninstalling the app or clearing storage removes the saved watch. App data and imported files stay inside the app sandbox. The emulator pauses when the activity goes into the background. The phone can reclaim the app under memory pressure.

## Controls

Tap or drag on the circular watch face. Hold Home for the power menu. Top and Back are the other physical buttons. The Sensors tab includes Rest, Walk, Run and Charge presets, plus individual fields. Radio simulates the SIM, network, incoming calls and SMS.

On the watch, open Find my phone and select Connect. Tap the arrow on the watch download screen. When the watch starts looking for a phone, use Connect on the Pair tab. Compare the displayed numbers and accept on the watch. Reconnect after a watch restart.

Transfers go from a local document to the watch, up to 32 MiB.

* Contacts accepts UTF-8 CSV with name,phone,email columns. Repeated imports may duplicate entries.
* Calendar accepts ICS and VCS. LG clears current watch events before importing.
* Install app accepts trusted webOS IPKs and ZIPs. Local ZIPs require Developer mode and a modified session. Enabling that mode restarts the watch and permits unsigned apps. Counter is a sample ZIP.
* Media sends a file to the watch download folder. Playback depends on the watch codecs.

## Build

Open this directory in Android Studio with JDK 17 and Android SDK 35. Run `gradlew.bat :app:assembleDebug` on Windows or `sh gradlew :app:assembleDebug` on Linux. The Gradle wrapper and plugin dependencies need a local cache or a network connection at build time. There is no download step at app startup.

The project includes the runtime binaries, standard library, offline protocol modules, kernel and firmware assets. No separate NDK build is needed for UI changes. For release builds set W120L_SIGNING_PROPERTIES to the absolute path of an external Java properties file containing storeFile, storePassword, keyAlias and keyPassword. A relative storeFile resolves from its parent directory. Run gradlew.bat :app:assembleRelease. Without this variable Gradle generates an unsigned release. The keystore and credentials stay outside the project. Changing signing keys prevents in-place upgrades, so retain your key if you intend to keep app data.

## Implementation

* MainActivity.kt implements storage preparation, lifecycle, watch display and controls. It reads a double-buffered 320 × 320 framebuffer and exchanges JSON with the supervisor over process pipes.
* app/src/main/assets/engine.py manages QMP over standard I/O, restart detection, snapshots, bonds and transfers. The companion uses the desktop LG protocol modules and private radio queues. No TCP or Bluetooth sockets are opened.
* app/src/main/jniLibs/arm64-v8a contains Android PIE executables libengine.so and libwatch.so and their supporting libraries. Keep native library extraction enabled. Executables launch from the package installation directory.
* native/ includes the Android board source with the framebuffer changes, CPython entry point and build headers. The common QEMU 8.2.2 tree is the sibling qemu directory. The packaged native build uses Android NDK r27d, CPython 3.14.2 for Android and ARM64 GLib, pixman and libfdt. The Android ARM64 build compiles native/coroutine-android.c instead of util/coroutine-ucontext.c to avoid cross-stack siglongjmp in Android libc. It does not use libucontext. Use the Android copies of msm_a3xx.c and a3xx_gfx.inc together for the Adreno model. The shader state is zero-initialized before the first triangle to prevent an invalid vertex read. The GPL and Python notices are in licenses/.
* The original eMMC SHA-256 is 61e064f642bb4be96e16d81ac19c197f7c84d4f51e6cd93a3688bbdef3930eda. Only the chosen QCOW2 session receives guest disk writes.