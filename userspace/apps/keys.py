#!/usr/bin/env python3
"""Presses keys on the running puck, over the USB cable: ./puck.sh key tab tab space, ./puck.sh key shift+tab, ./puck.sh key text:hello

Names: tab space return esc delete left right up down home end pageup pagedown f1..f12, letters, digits and - = [ ] \\ ; ' ` , . /
With shift+, ctrl+, alt+, cmd+ in front. text:... types what follows, hold:MS: in front of a key holds it that long, wait:MS waits.
The first key attaches the keyboard, ten seconds without one unplug it again (since v605; before, it stayed until the next start). While it is
attached visionOS folds its own keyboard up to a bar without keys."""
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
WORK = Path(os.environ.get('PUCK_WORK') or Path.cwd())     # where the disk server and the log collector run: their folders are tmp/ there
sys.path.insert(0, str(ROOT / 'drivers/QcomXnuUsbDebug/scripts'))
KEYBOARD = 8        # AxrpuckTouch.cpp sendKey
MODIFIERS = {'ctrl': 1, 'shift': 2, 'alt': 4, 'cmd': 8}
KEYS = {'return': 40, 'esc': 41, 'delete': 42, 'tab': 43, 'space': 44, 'home': 74, 'pageup': 75, 'end': 77, 'pagedown': 78,
        'right': 79, 'left': 80, 'down': 81, 'up': 82}
KEYS |= {chr(ord('a') + i): 4 + i for i in range(26)} | {d: 30 + i for i, d in enumerate('1234567890')} | {f'f{i + 1}': 58 + i for i in range(12)}
KEYS |= dict(zip('-=[]\\', range(45, 50))) | dict(zip(";'`,./", range(51, 57)))
SHIFTED = dict(zip('!@#$%^&*()_+{}|:"~<>?', '1234567890-=[]\\;\'`,./'))


def key(name):
    """(usage, modifiers) of e.g. "shift+tab"."""
    *held, last = name.split('+') if len(name) > 1 else [name]
    try:
        return KEYS[last], sum(MODIFIERS[m] for m in set(held))
    except KeyError as error:
        raise ValueError(f'no key {error.args[0]!r}') from None


def typed(character):
    if character == ' ':
        return KEYS['space'], 0
    if character in SHIFTED:
        return KEYS[SHIFTED[character]], MODIFIERS['shift']
    if character.lower() not in KEYS:
        raise ValueError(f'cannot type {character!r}')
    return KEYS[character.lower()], MODIFIERS['shift'] if character.isupper() else 0


def steps(words):
    """What to do for each word: (usage, modifiers, milliseconds), usage 0 for a wait. All is checked before the first key."""
    out = []
    for word in words:
        if word.startswith('text:'):
            out += [(*typed(c), 40) for c in word[5:]]
        elif word.startswith('wait:'):
            out.append((0, 0, int(word[5:])))
        elif word.startswith('hold:'):
            ms, _, name = word[5:].partition(':')
            out.append((*key(name), int(ms)))
        else:
            out.append((*key(word), 60))
    return out


def press(send, usage, modifiers, ms):
    count = min(max(round(ms / 8) + 1, 3), 255)     # the last report lets go
    for _ in range(300):
        reply = send(usage, modifiers, count)
        if reply == 'queued':
            time.sleep(count * 0.0085 + 0.03)
            return
        if reply != 'busy':
            raise RuntimeError(f'the puck answered {reply}')
        time.sleep(0.02)
    raise RuntimeError('the puck stays busy')


def main(words):
    if not words or words[0] in ('-h', '--help'):
        print(__doc__)
        return 0
    import xnu_usb_control as control
    socket = max(WORK.glob('tmp/qud-xnu74*/usb-control.sock'), key=lambda at: at.stat().st_mtime,      # the bridge starts a new folder
                 default=WORK / 'tmp/qud-xnu74-r1/usb-control.sock')                                 # each time it finds the puck again

    def send(usage, modifiers, count):
        argument = control.pointer_argument(dx=usage, dy=modifiers, buttons=KEYBOARD, count=count)
        return control.execute_cli_request(socket, 'POINTER', 5.0, argument).fields['state']
    try:
        for usage, modifiers, ms in steps(words):
            if usage:
                press(send, usage, modifiers, ms)
            else:
                time.sleep(ms / 1000)
    except (ValueError, RuntimeError, OSError, control.ControlError) as error:
        print(f'puck: {error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
