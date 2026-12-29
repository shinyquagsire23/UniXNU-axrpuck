# Programs that run on the puck beside visionOS

| Folder | What | Runs as |
|---|---|---|
| `glassesd` | the glasses: connection, settings, head and hand poses for the compositor, colour camera for screenshots | `mtmergeprops` |
| `slam` | the head tracker (Basalt), a library in glassesd | |
| `hands` | the hand tracker and the Hands app that carries it. **Without the models: they hold Meta's weights** | an installed app |
| `arkit` | stand-in for Apple's `arkitd`: hands for apps | `arkitd` |
| `dpin` | Display Input: shows the screen of a computer on the data port (DisplayPort input) | an installed app |
| `apps` | installs and controls apps over the USB cable; `install.py` and `keys.py` are its Mac side | `puck_apps` |
| `logconsole` | visionOS's log on the USB console | `DumpPanic` |
| `wifi_supplicant_main.c` | see [WIFI_BLUETOOTH.md](../WIFI_BLUETOOTH.md) | |

The names are those of launchd jobs that visionOS has anyway and the puck does not need. The add-on image lays the programs over `/usr/libexec`
(`patches/xnu-12377/niobe-tools-addon.patch`), so nothing of the system volume changes.

Each folder has a `build.sh`, which runs its tests on the Mac first and leaves everything in `out/` (not in Git). They need Xcode with the visionOS SDK. In this order:

```sh
userspace/slam/build.sh xros        # BASALT_SRC: a checkout of the Basalt fork. Leave it out, and the head turns but does not move
userspace/glassesd/build.sh         # builds logconsole, too
userspace/arkit/build.sh
userspace/apps/build.sh /Volumes/…  # the system volume of visionOS 24N124: its installd gets one more load command. Never pass on `out/`
userspace/hands/build.sh            # HANDS_SOURCE: UmeFrame's tracker, HANDS_MODELS: the models, both yours to bring. Never pass on Hands.app
```

Large things go to `out/slam` and `out/onnxruntime` at the top of the repository; either may be a link to another place.
The scripts of the Mac that pack the image and serve the disk (`puck.sh`, `tools/puck_*`) are in the bring-up repository, not here.
