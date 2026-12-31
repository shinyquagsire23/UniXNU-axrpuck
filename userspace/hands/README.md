# Hands on the puck

    userspace/hands/build.sh && ./puck.sh install userspace/hands/out/Hands.app      # on
    ./puck.sh install --remove org.unixnu.puck.hands                                   # off

`puck_hands` finds the wearer's hands in the pictures of the glasses' two tracking cameras. It lives in an app, with its runtime and its models,
so that a new version or another model needs no new image and no restart.

- `hands_shared.h`: the memory between glassesd and the program. Two pictures in, 26 joints for each hand out, OpenXR's order and axes, seen from the head.
- `hands_core.h`: the two calls a model has to offer. `hands_quest3.cpp` does it with UmeFrame's tracker (MIT, taken from the monado-aura checkout) and
  the Quest 3 models. `tests/hands_madeup.cpp` does it without a model (`build.sh madeup`): a hand that pinches every five seconds, and so
  taps whatever the head looks at (`STILL=1`: it never does; `DRAW=300`: it holds each pinch for three seconds and moves 12 cm after 300 ms;
  `KEYS=1`: with the head of `head-sway=3`, which comes down onto the lower rows of a keyboard step by step, it pinches once in each step; `KEYS=2`: it
  touches the key with the index finger instead, along the line of sight; `MENU=3 GAZED=1`: it is held up open, then turned over, with the hand menu's
  button where the head looks, and pinches for 0.13 and 0.3 s on each side. Needs `head-sway=0`; `TILT=45`: turned over only that far, as people do;
  `CURL=1`: the index finger opens and closes, too; `BEHIND=1`: the fingertips are behind the button, as measured on a wearer).
- `RECORD=1 sh build.sh`: the real app, which also puts the joints of every hand it sees into the USB log (`hands: rec`, about 11 KB a second for each hand).
  Numbers, no pictures. To see what a real hand does that the made-up one does not.
- `../glassesd/handfeed.c` starts the program (it looks for the app every five seconds), gives it every second picture, or all 30 a second while a hand is in view, and puts index
  finger, thumb and palm where the stereo library takes visionOS's simulated hands from. `handworld.h`: the turn into the world and the pinch.
  A pinching hand stands still for visionOS until it moved 5 mm (`HAND_PINCH_HOLD`), or taps would scroll: visionOS follows the index finger's tip.
- The compositor draws both hands as capsules over what is farther away than they are (`xr/AxrpuckHands.h` in UniXNU-axrpuck), with the hand's own
  shape in black below: that is clear on the glasses, so the real hand shows and not the keyboard. Boot argument `view-hands=0`: not.

**Load** (worn, 2026-12-26 and 27, `handload.py` of the bring-up repository): one hand 12 to 21 ms a picture, two about 26, so two hands get some 24 of the 30
pictures a second. The head tracker takes 16 to 20 ms when worn, with hands at 15 or at 30 a second.

**Later: 30 a second without a hand in view, too** (the user's aim, to find hands sooner), with the networks on the Hexagon DSP instead of the processor.
The picture rate is not what holds it up today: after 5 s without hands the tracker searches every 200 ms (`idle_search_ms`), one camera at a time, and a
search takes 62 to 66 ms. A hand that only one camera sees can wait 400 ms for its turn.

- `app/main.swift`: the app's window shows the joints as the wearer sees them, the gap between thumb and index finger and the pinches, and on request
  draws them in the room over the real hands. It asks the tracker for them over the loopback (UDP 47826): joints only, never pictures.
- `survey.h` (`build.sh survey`): counts, while hands are followed, which way of giving the pictures to the detector names left and right correctly.
- `patches/`: changes to UmeFrame's tracker, put on a copy in `out/ume`. `other-side.patch`: the detector's word for left or right was final, so a hand it
  got wrong was rejected by the model again and again (v445: the user's right hand in 0 pictures, the left in 733). A rejected find is now tried once as
  the other hand, and a second hand that gets the followed hand's name becomes the other one. With the patch both hands
  track (user, 2026-12-25: right in 791 pictures, left in 603; three times the detector's left hand was the right one).
  `near-thumb.patch`: every other picture of a calm hand is left out, also while the fingers close; now none is while the thumb is within 40 mm.
- `pinch.h`: when thumb and index finger pinch, for glassesd and the app's window. glassesd logs `gaps` lines (between the last bones / the tips, in mm,
  `*` while it counts as a pinch) whenever they are near each other: set the limits by those, not by guessing.

The pictures show the room: they go through memory without a name that only the two programs have, never to the disk. The program gives up root before
it does anything, and glassesd goes on without it when it ends.

The models hold Meta's weights: neither they nor the app belong in Git or in anybody else's hands. A `hands.conf` beside them changes the tracker's settings.

What the models cost on the puck (median ms, v438, 2026-12-25):

| Model | 1 thread | 2 threads | 3 threads | when |
|---|---|---|---|---|
| det_v81_int8 | 63.3 | 32.4 | 24.0 | looking for hands |
| fwdpe_2view_int8 | 21.1 | 13.2 | 11.4 | each hand both cameras see, each picture |
| fwdpe_1view_int8 | 11.4 | 7.5 | 6.6 | each hand one camera sees |
| fwdpe_scale_int8 | 20.3 | 12.9 | 10.7 | once, the hand's size |
| palm_detection_lite | 33.9 | 19.9 | 17.1 | |
| hand_landmark_lite | 19.5 | 11.6 | 10.4 | |

ONNX Runtime is built from source (`runtime.sh`). Do not take Microsoft's ready-made library: it sends telemetry by default (its Privacy.md), and
`build.sh` refuses it. The first runs here on 2026-12-25 used it by mistake.
