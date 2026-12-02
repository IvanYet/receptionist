#!/usr/bin/env python3
"""Start Wei Heng's V3.2 yellow face ON THE MINI SCREEN, every time, with no clicking.

Why (1 Dec): the face reopens where its settings file says. The saved position
(~/.config/weiheng_yellow_face/screen_position.json = x 100, y 120) is on the MAIN screen,
so the face went fullscreen there and had to be pushed across by hand.

What this does, at every launch:
  1. asks X11 (xrandr) where the mini screen is: FACE_MONITOR=<name> if set, else the
     screen whose size is 1024x600 (the Mediatrix mini display), else the non-primary one;
  2. writes the centre of that screen into a PRIVATE settings folder
     (~/.cache/receptionist_face/weiheng_yellow_face/screen_position.json);
  3. starts the unchanged face/scripts/start_face.sh with XDG_CONFIG_HOME pointing there.
The face then opens on the mini screen and switches itself to fullscreen there.

The face code and your own ~/.config file are NOT changed. If no mini screen is found,
the face starts the normal way (your saved position).

  python3 face_on_mini.py            # started by task_manager/main.py (receptionist)
  FACE_MONITOR=HDMI-1-0 python3 face_on_mini.py
"""
from __future__ import annotations

import json
import os
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
START = HERE / 'face' / 'scripts' / 'start_face.sh'
PRIVATE = Path(os.path.expanduser('~/.cache/receptionist_face'))
WINDOW = (800, 480)                 # the face's own window size before fullscreen (tk_renderer)
MINI_SIZE = (1024, 600)

# xrandr --listmonitors line:  " 1: +HDMI-1-0 1024/255x600/255+1920+0  HDMI-1-0"
_MON = re.compile(r'^\s*\d+:\s+\+?(\*?)(\S+)\s+(\d+)/\d+x(\d+)/\d+([+-]\d+)([+-]\d+)')


def parse_monitors(text: str):
    """-> list of dict(name, w, h, x, y, primary) from `xrandr --listmonitors`."""
    out = []
    for line in text.splitlines():
        m = _MON.match(line)
        if m:
            star, name, w, h, x, y = m.groups()
            out.append(dict(name=name, w=int(w), h=int(h), x=int(x), y=int(y), primary=bool(star)))
    return out


def pick_mini(monitors, wanted_name=None):
    """The mini screen: by name, else 1024x600, else the only non-primary screen."""
    if wanted_name:
        for m in monitors:
            if m['name'] == wanted_name:
                return m
        return None
    for m in monitors:
        if (m['w'], m['h']) == MINI_SIZE:
            return m
    others = [m for m in monitors if not m['primary']]
    return others[0] if len(monitors) > 1 and len(others) == 1 else None


def window_position(mon):
    """Top-left for the face's 800x480 window, centred on the screen (kept inside it)."""
    x = mon['x'] + max(0, (mon['w'] - WINDOW[0]) // 2)
    y = mon['y'] + max(0, (mon['h'] - WINDOW[1]) // 2)
    return x, y


def main():
    env = dict(os.environ)
    try:
        text = subprocess.run(['xrandr', '--listmonitors'], capture_output=True, text=True,
                              timeout=5).stdout
    except Exception as exc:
        text = ''
        print('[face-on-mini] xrandr failed (%r)' % exc, flush=True)
    mons = parse_monitors(text)
    mini = pick_mini(mons, os.environ.get('FACE_MONITOR'))
    if mini is None:
        print('[face-on-mini] mini screen NOT found (%s) - starting the face the normal way'
              % ', '.join('%s %dx%d' % (m['name'], m['w'], m['h']) for m in mons), flush=True)
    else:
        x, y = window_position(mini)
        cfg = PRIVATE / 'weiheng_yellow_face' / 'screen_position.json'
        cfg.parent.mkdir(parents=True, exist_ok=True)
        cfg.write_text(json.dumps({'x': x, 'y': y}, indent=2) + '\n', encoding='utf-8')
        env['XDG_CONFIG_HOME'] = str(PRIVATE)       # only for the face process
        print('[face-on-mini] mini screen %s %dx%d at (%d, %d) -> face window at (%d, %d)'
              % (mini['name'], mini['w'], mini['h'], mini['x'], mini['y'], x, y), flush=True)
    sys.stdout.flush()
    # exec: the face becomes this process, so Ctrl+C / launch shutdown reach it directly.
    os.execvpe('bash', ['bash', str(START)] + sys.argv[1:], env)


if __name__ == '__main__':
    main()
