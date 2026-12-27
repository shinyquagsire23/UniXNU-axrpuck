# Apple Services test — 2026-12-27

Sanitized text report for the `apple-services-sheng` branch. Proprietary libraries, device images, logs, screenshots, identity seeds, and account data are not included.

## Build and boot

- Kernel candidate SHA-256: `deb4439839dbb01be193a4cb6e4894cb5635671df3d79b6af7c8be34fb25e160`.
- Test image SHA-256: `227d5687dd4153fbba5c055c64d0d3bf0a9737803ac4b4da371b94bbbb23f005`.
- The payload reused the existing v550 trust cache and GPU add-on; the kernel and payload came from the isolated core and board branches.
- The image started with `fastboot boot` at 100% battery. No partition was flashed and Android remained the default boot.
- The prelink report remains experimental: `mapping_complete=false`, `runtime_qualified=false`, and `loadable=false`, with the two allowed baseline missing sites and baseline stubs.
- The puck reached visionOS. USB bridge, root/Data mounts, AES known-answer tests, GPU firmware, audio DSP, launchd, `fairplayd.H2`, and `puck_apps` started.
- Keystore calls included selectors 0, 7, 14, and 107 with result 0.
- After testing, `./puck.sh reset` returned the puck to Android.

## StoreCheck

The original XROS 26 diagnostic app was trusted but failed IPA extraction on visionOS 27.2.1. Retargeting it to XROS 27 fixed installation.

The XROS 27 app reported:

- Activation state `Activated`.
- FairPlayIOKit `present` and AppleKeyStore `present`.
- App Store `not installed`.
- Software key creation succeeded; Secure Enclave key creation returned `NSOSStatusErrorDomain -4`.
- After-first-unlock, when-unlocked, and passcode-set keychain items all passed keep/read/delete checks.
- One applekeystored selector-43 call returned `0xe00002c7`.
- `kern.hv_vmm_present` was 1 in StoreCheck, which is not in the `vmm-hide` list. This does not test the listed daemons.

No identity fields were requested. No account sign-in, online activation, provisioning, or purchase occurred.

## CoreFPCheck

A nested-helper app initially reached `posix_spawn: Operation not permitted`. The test app was changed to link the helper into one pure-arm64 Mach-O and run it on a pthread. No kernel sandbox exception was added.

The app carries the six proprietary ARM64 ELF libraries only as ignored local resources. Its generated local Info.plist selects a deterministic device-ID override; the seed is not committed.

On the test image:

- `state=ready`, `arch=arm64`, and `lib_loaded=true`.
- `device_id_source=override`.
- All reported `apple_modules` flags were true: CoreFP core, SAP, SAP prime, ADI, ADI provisioning, ADI OTP, FPDI, FPDI lifecycle, KD/FPS, and KD/FPS decrypt.
- Separate NAC init/key-establishment/sign and FPS SPC/CKC `exports` flags were false.
- SAP init returned status 0/session 1; teardown returned status 0.
- FPDI create returned status 0/session 2/528 bytes; destroy returned status 0.
- KD CanProcessCKC returned status 0/value 0.
- ADI status returned status 0/value -45061, the expected unprovisioned result.

These were local calls only. No KSM, OTP, provisioning, account, or playback operation was attempted.

## Host verification

- All six CoreFP helper tests pass after splitting the reusable entry point from `daemon_main.c`.
- Installer package/signing and key tests pass, including nested entitlement preservation.
- StoreCheck stage tests pass.
- Component, MusicBridge, sidecar, Apple Auth build, IDS, AirDrop, macOS integration, board, and all 67 XnuPrelink tests pass.
- The board porting-record check passes with both the branch and latest upstream checkers.
- Reviewed niobe prelink mappings are pinned at XnuPrelink `9c2d3169bdfceb4efb861ede02d01416db263e4e`.
- The documentation site builds with `npm ci && npm run build`.

## Remaining limits

1. Actual Apple Music playback is not demonstrated. The visionOS image has no Music.app, and the Android APK is not a general Android runtime.
2. NAC/FPS exports are false; no SPC/CKC or media-decryption pipeline has run on the puck.
3. FairPlayIOKit is present and fairplayd started, but no log shows the deterministic fallback identity being requested. Serial, MLB, unique-device-id, and product-identity behavior remain unverified.
4. Daemon-specific `vmm-hide` behavior remains unverified. StoreCheck's own value of 1 is expected.
5. Selector 43 returned `0xe00002c7` in the StoreCheck path. Software keybag/reference-key behavior needs a focused probe. Keychain calls ran, but persistence across a controlled reboot was not tested.
6. `aks-data-identity=1` is load-only; identity creation was not enabled. Any network KSM, online provisioning, or Apple Account sign-in needs a separate explicit decision.
