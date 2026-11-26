"""Tiny editor for Nav2 .pgm maps: draw walls, erase obstacles, mark unknown.

    python map_editor.py src/my_esp_driver/maps/receptionist_map.pgm

Tools (press the key, then use the mouse):
  w  WALL    click start point, click end point -> straight black wall
  f  FREE    drag to paint free space (removes obstacles / noise)
  u  UNKNOWN drag to paint unknown (grey; robot will not plan through it)
  [ ]        smaller / bigger brush (and wall thickness)
  z          undo
  y          redo
  s          save (overwrites the .pgm; keep a backup)
  q          quit (asks nothing; save first)
Mouse wheel zooms is not supported; the map is shown enlarged instead.
"""

import sys

import cv2
import numpy as np

OCCUPIED, FREE, UNKNOWN = 0, 254, 205
NAMES = {"w": "WALL", "f": "FREE", "u": "UNKNOWN"}


def main():
    path = sys.argv[1]
    grid = cv2.imread(path, cv2.IMREAD_UNCHANGED)
    if grid is None:
        raise SystemExit(f"Cannot read {path}")
    scale = max(1, min(4, 1000 // max(grid.shape)))
    state = {"tool": "w", "brush": 2, "start": None, "drag": False, "mouse": (0, 0), "dirty": False}
    history = []
    redo = []

    def checkpoint():
        history.append(grid.copy())
        redo.clear()  # a new edit discards undone steps

    def to_map(x, y):
        return min(grid.shape[1] - 1, x // scale), min(grid.shape[0] - 1, y // scale)

    def paint(point):
        value = FREE if state["tool"] == "f" else UNKNOWN
        cv2.circle(grid, point, state["brush"], value, -1)
        state["dirty"] = True

    def on_mouse(event, x, y, flags, _):
        point = to_map(x, y)
        state["mouse"] = point
        if state["tool"] == "w":
            if event == cv2.EVENT_LBUTTONDOWN:
                if state["start"] is None:
                    state["start"] = point
                else:
                    checkpoint()
                    cv2.line(grid, state["start"], point, OCCUPIED, max(1, state["brush"]))
                    state["start"], state["dirty"] = None, True
            elif event == cv2.EVENT_RBUTTONDOWN:
                state["start"] = None  # cancel a wall
        else:
            if event == cv2.EVENT_LBUTTONDOWN:
                checkpoint()
                state["drag"] = True
                paint(point)
            elif event == cv2.EVENT_MOUSEMOVE and state["drag"]:
                paint(point)
            elif event == cv2.EVENT_LBUTTONUP:
                state["drag"] = False

    window = "map editor - w wall | f free | u unknown | [ ] size | z undo | y redo | s save | q quit"
    cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(window, on_mouse)
    while True:
        view = cv2.cvtColor(grid, cv2.COLOR_GRAY2BGR)
        view = cv2.resize(view, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
        mx, my = state["mouse"]
        if state["tool"] == "w" and state["start"] is not None:
            sx, sy = state["start"]
            cv2.line(view, (sx * scale, sy * scale), (mx * scale, my * scale), (0, 0, 255),
                     max(1, state["brush"]) * scale)
        else:
            cv2.circle(view, (mx * scale, my * scale), state["brush"] * scale, (0, 160, 255), 1)
        label = (f"{NAMES[state['tool']]}  size {state['brush']} px = {state['brush'] * 5} cm"
                 f"{'  *unsaved*' if state['dirty'] else ''}")
        cv2.rectangle(view, (0, 0), (view.shape[1], 24), (40, 40, 40), -1)
        cv2.putText(view, label, (6, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1)
        cv2.imshow(window, view)

        key = cv2.waitKey(20) & 0xFF
        if key == 255:
            if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
            continue
        char = chr(key)
        if char in NAMES:
            state["tool"], state["start"] = char, None
        elif char == "[":
            state["brush"] = max(1, state["brush"] - 1)
        elif char == "]":
            state["brush"] = min(30, state["brush"] + 1)
        elif char == "z" and history:
            redo.append(grid.copy())
            grid[:] = history.pop()
            state["dirty"] = True
        elif char == "y" and redo:
            history.append(grid.copy())
            grid[:] = redo.pop()
            state["dirty"] = True
        elif char == "s":
            cv2.imwrite(path, grid)
            state["dirty"] = False
            print(f"Saved {path}")
        elif char == "q":
            break
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
