#!/bin/bash
# Start the receptionist control panel, then open http://127.0.0.1:8090
# (only reachable from this laptop). Ctrl+C closes the panel; the robot keeps
# running until you press "End everything" on the page.
PANEL="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$PANEL/../.." && pwd)"
cd "$REPO/robo_cup_robot/navigation" || exit 1
exec ./ros.sh bash -c "cd '$REPO' && PYTHONPATH='$REPO':\$PYTHONPATH exec .robot-venv/bin/python -u '$PANEL/server.py'"
