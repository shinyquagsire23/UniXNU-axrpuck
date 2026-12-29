# Apps on the puck

    ./puck.sh install MyApp.ipa            # or MyApp.app from Xcode's build products
    ./puck.sh install --remove com.example.MyApp

Build for a visionOS device (Xcode: "Any visionOS Device"; signing may be off, `CODE_SIGNING_ALLOWED=NO`). Simulator builds do not run on the
puck, and apps from the App Store are encrypted for their buyer. `example/` is a small app that builds without an Xcode project.

More over the same cable:

    ./puck.sh open ID, ./puck.sh close ID  # an app by its bundle identifier
    ./puck.sh key tab down space           # keys; also shift+tab, text:hello, hold:500:down, wait:200
    ./puck.sh tool FILE                    # swaps one of the image's own programs until the next start, for tests
    ./puck.sh stacks PROGRAM               # ends a program (abort) and logs its stacks
    ./puck.sh logs PROGRAM                 # from now on all of its log lines, not only errors. PROGRAM.debug: debug lines too; PROGRAM.off: undo
    ./puck.sh shot                         # takes a screenshot and copies it to tmp/shots
    ./puck.sh shot last                    # copies the newest picture or film there is
    ./puck.sh record, ./puck.sh record stop  # a screen recording with sound; the second copies it to tmp/shots
    ./puck.sh room off, ./puck.sh room on  # whether both show the room

Tab, arrows and Space need Full Keyboard Access (Settings > Accessibility > Keyboards & Typing). Click once inside the window first: until then the
focus is not in the app. While keys come from the Mac visionOS folds its own keyboard up to a bar
without keys; ten seconds after the last one it is back.

Files go the same way, checked with SHA-256 at the other end, 35 MB/s in the first test (2026-12-28):

    ./puck.sh push film.mov game.iso       # into visionOS's Downloads (Files: On My Apple Vision Pro)
    ./puck.sh push a.zip --to Work         # into a folder there, which is made; a full path below /private/var also works
    ./puck.sh push game.iso --app com.example.MyApp    # into the app's own Documents folder
    ./puck.sh files, ./puck.sh pull "a file"           # what is there, and one of them into the current folder

Nothing is written over without `--replace`. A pushed file is copied into `tmp/apps` first, so this Mac needs room for it.

Screenshots and recordings show the room behind what visionOS drew, from the glasses' colour camera, which is on only while one is taken
(userspace/glassesd/roomfeed.mm). `./puck.sh room off` leaves it out, for good; a screenshot is then transparent where nothing was drawn. The Home
and X buttons of the glasses together take one too. The first one after a while takes two seconds. Recordings have 36 pictures a second on the 72 Hz display: visionOS's recorder works the rate out in 32 bits, which overflows
with this board's timebase (8.5 a second), so `installer.m` states it.

How it works:

1. `install.py` signs the app ad hoc (4 KiB pages, its own entitlements plus `application-identifier` and `get-task-allow`), collects the code
   hashes of everything in it, and leaves the package where the disk server offers it to the puck (`puck_usbdisk.py --apps`, UXBK PACKAGE).
2. `installer.m` (on the puck, `/usr/libexec/puck_apps`, started by glassesd) asks every two seconds, reads the package, checks its SHA-256, gives the
   hashes to the kernel's trust cache and the .ipa to visionOS's own installer, and reports back over the cable.
3. `installhook.c` (loaded into installd) turns on installd's own switch for systems without enforced signatures, so that it takes an ad-hoc one.

Limits set on purpose: everything needs the boot argument `apps=1`. Packages come over the USB cable only; nothing listens on a network. The kernel's
three calls need root and an entitlement, and the kernel still runs only code whose hash it was given.

An open app is closed first (from v447). visionOS otherwise waits for as long as its window is in use, and the installer gives up after 170 s.

The kernel forgets the hashes at every start. The installer keeps them in `/private/var/db/com.unixnu.puck.apps`, one file for each app, and gives them
back when it starts; an app opened in the first seconds of a start may be refused.

`build.sh` tests the package format and builds everything for the add-on (`out/`, not in Git: installd is Apple's program with one more load
command). `APPS=1` makes the packaging script include it.
