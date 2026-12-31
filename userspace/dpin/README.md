# Display Input

The puck's data port as a DisplayPort input: a computer on the cable sees a display named AXR Puck, and this app shows its screen in a window.
visionOS has nothing of the kind, so the app is our own.

    sh build.sh                       # out/Display.app; needs Xcode with the visionOS SDK and a Metal compiler (MKMETALLIB, see build.sh)
    ./puck.sh install out/Display.app
    ./puck.sh open org.unixnu.puck.dpin

- The input is on while the app asks for pictures (`kern.axrpuck_dpin`, `package/AxrpuckDpInView.h`). An app that ended asks for none;
  the kernel then gives the lanes back, and the cable is USB 3 again some seconds later. While the input is on it is USB 2.
  A clock of the app's own asks every half second, besides the display's ticks: those stop when visionOS's whole interface stands still, and after
  three seconds without a question the computer lost its display. A window closed with its X only puts the app in the background: the input then stays on
  for 25 s more, so opening it again at once finds the picture still there.
- The picture: 1920x1080 at 72 Hz, YCbCr 4:2:2. Each one is copied out of the kernel's ring (0.6 ms), turned into colours by `app/unpack.metal` and handed to
  RealityKit as a `LowLevelTexture` on a flat or curved screen.
- A tap on the screen shows and hides the button for the curved screen and the window's bar.
- A Switch 2 wants its own dock. The kernel tells it from a computer by who feeds whom (`dpin_source`, `package/AxrpuckDpInLink.h`): a host that takes its power
  from the puck gets the port as a dock, for as long as it is plugged in. It is fed from the puck's battery.
- Sound: 48 kHz stereo, played as the app's own (since v637; choose "AXR Puck" as the computer's sound output).
- Mouse and keyboard (`app/remote.swift`, from v643; tried on a Mac): while the input is on, the port's USB 2 side is also a mouse and a keyboard, and the button
  with the arrow hands them to the hands. A short pinch clicks, a pinch held still and let go is a right click, one that moves at once scrolls, one held still and then
  moved drags. The trackpad's pointer moves the computer's. A keyboard's keys go on as they are; the letters of visionOS's own keyboard are typed as on a US keyboard.
  Only a program with this app's entitlement can send. `defaults`' "natural" (on) is for a computer that turns the wheel round, as a Mac does.
  A screen narrower than 16:9 that is mirrored has black bars at its sides, and the computer counts places without them: the app finds the bars in the picture.
  macOS opens its Keyboard Setup Assistant for a keyboard it does not know; it can be quit.
- A keyboard connected to the puck goes to the computer by itself, and visionOS's own stays away; the button takes the hands and keys off again.
- The camera button saves the next picture as it was sent, 1920x1080 as a PNG, to Photos (`app/picture.swift`). visionOS asks once.
- A console has no use for a mouse and keyboard, but takes a controller on the same cable (`app/console.swift`; a Switch 2 takes both kinds, with pairing and buttons, 2026-12-30). The menu with the gamepad
  offers the right Joy-Con 2, which is a mouse too, the Pro Controller 2 or the GameCube controller with its analog triggers (not tried yet); none at first, as it takes a player's place. As a Joy-Con: moving moves its pointer,
  a click is R, a right click ZR, scrolling the stick. A gamepad connected to the puck plays any of them, its buttons by place; the trackpad
  of a DualSense or DualShock 4 is the Joy-Con's mouse, pressed R, with two fingers ZR. The app has to claim the gamepad, or visionOS makes
  pinches and directions of it: `GCSupportsControllerUserInteraction` and `GCSupportedGameControllers` in Info.plist, and a `GCEventInteraction` on the view that is looked at. Two Joy-Cons at once are not possible: a charging grip is a USB hub with both behind it, three addresses, and the port's controller has one. Keys: return and space A, escape
  and backspace B, X, Y, C, H Home, P Capture, `[` `]` L and R, 1 2 ZL and ZR, 3 4 SL and SR, `-` `=` Minus and Plus; arrows the stick, or on the Pro Controller the cross, with WASD
  and IJKL as its sticks. `defaults`' "padgain" (1.5) is the mouse's speed.
- The program is on NativeMetal's list of the image (`puck_dpin NATIVE_METAL_WAIT_SHARED=1`).
