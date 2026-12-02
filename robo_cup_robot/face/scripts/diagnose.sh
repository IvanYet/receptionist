#!/usr/bin/env bash
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT" || exit 1
printf '\n[face] DIAGNOSTIC: shell is executing.\n'
printf 'Location: %s\n' "$PWD"
printf 'Session=%s  DISPLAY=%s  WAYLAND_DISPLAY=%s\n' "${XDG_SESSION_TYPE:-unset}" "${DISPLAY:-unset}" "${WAYLAND_DISPLAY:-unset}"
PY="${FACE_PYTHON:-/usr/bin/python3}"
"$PY" --version
"$PY" - <<'CODE'
from pathlib import Path
import sys
print('[face] Python executable:',sys.executable,flush=True)
for x in ['smile','normal','sleep']:
 p=Path('assets')/(x+'.gif')
 print('[face]',p,'size:',p.stat().st_size if p.exists() else 'MISSING',flush=True)
try:
 import tkinter
 print('[face] tkinter installed: Tk',tkinter.TkVersion,flush=True)
except Exception as exc:
 print('[face] tkinter ERROR:',repr(exc),flush=True)
try:
 import rclpy
 print('[face] ROS Python rclpy installed',flush=True)
except Exception as exc:
 print('[face] rclpy not currently importable:',repr(exc),flush=True)
CODE
printf '[face] Diagnostic finished. If preview stays blank, run it directly:\n'
printf '%s -u -m weiheng_face_bridge.face_node --preview\n' "$PY"
