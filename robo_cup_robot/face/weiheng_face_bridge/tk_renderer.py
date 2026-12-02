"""Animated Tk face GUI with once-off mini-screen placement calibration.

The face window is moved manually to the mini HDMI screen once. On entering
fullscreen with F11, its pre-fullscreen position is saved to the user's config
folder. Future launches restore that position, allow the window to map, and
request fullscreen. Desktop/window-manager limitations may require F11 again.
No ROS 2 task logic or GIF bytes are changed by this module.
"""
from __future__ import annotations
import json
import os
from pathlib import Path
import sys
from .renderer import locate_assets
from .protocol import normalize_expression


def position_file():
    """Stable per-user calibration file, shared by preview and ROS player."""
    config_home = Path(os.environ.get('XDG_CONFIG_HOME') or (Path.home() / '.config'))
    return config_home / 'weiheng_yellow_face' / 'screen_position.json'


def load_position():
    file = position_file()
    try:
        obj = json.loads(file.read_text(encoding='utf-8'))
        x, y = obj['x'], obj['y']
        if type(x) is not int or type(y) is not int:
            raise ValueError('screen coordinates must be integers')
        if abs(x) > 16384 or abs(y) > 16384:
            raise ValueError('screen coordinates are out of range')
        return x, y
    except FileNotFoundError:
        return None
    except (ValueError, KeyError, TypeError, OSError) as exc:
        print(f'[face] WARNING: invalid saved position, starting windowed: {exc}', flush=True)
        return None


def save_position(x, y):
    file = position_file()
    file.parent.mkdir(parents=True, exist_ok=True)
    # Atomic replacement avoids leaving truncated configuration on crash.
    tmp = file.with_suffix('.tmp')
    tmp.write_text(json.dumps({'x': int(x), 'y': int(y)}, indent=2) + '\n',encoding='utf-8')
    tmp.replace(file)
    print(f'[face] Saved mini-screen position ({x}, {y}) in {file}', flush=True)


class TkFaceWindow:
    def __init__(self, initial='smile', *, fullscreen=False, preview=False,
                 windowed=False, reset_position=False):
        try:
            import tkinter as tk
        except ImportError as exc:
            raise RuntimeError('tkinter is missing. Run: sudo apt install python3-tk') from exc
        self.tk = tk
        try:
            self.root = tk.Tk()
        except tk.TclError as exc:
            raise RuntimeError('Cannot open an Ubuntu graphical window. '
                               'Check echo $DISPLAY and echo $WAYLAND_DISPLAY. ' + str(exc)) from exc
        self.root.title('Wei Heng RoboCup - Robot Face')
        self.root.configure(bg='black')
        self.root.minsize(320, 240)
        self.windowed = windowed
        if reset_position:
            try:
                position_file().unlink(missing_ok=True)
                print('[face] Previous screen calibration cleared.', flush=True)
            except OSError as exc:
                print(f'[face] WARNING: could not clear calibration: {exc}',flush=True)
        saved = load_position()
        if saved:
            x, y = saved
            self.root.geometry(f'800x480{x:+d}{y:+d}')
            print(f'[face] Restoring saved mini-screen coordinates: ({x}, {y})',flush=True)
        else:
            self.root.geometry('800x480+100+100')
            print('[face] First run: drag window to mini display and press F11 once.',flush=True)
        self.root.bind('<F11>', self.toggle_fullscreen)
        self.root.bind('<Escape>', self.exit_fullscreen)
        self.root.bind('<KeyPress-q>',lambda event: self.request_close('keyboard q'))
        self.root.protocol('WM_DELETE_WINDOW',lambda: self.request_close('window close button'))
        if preview:
            for key, expression in [('1','smile'),('2','normal'),('3','sleep')]:
                self.root.bind(key,lambda event,name=expression:self.set_expression(name))
        self.label = tk.Label(self.root,bg='black',bd=0,highlightthickness=0)
        self.label.pack(fill='both',expand=True)
        self.label.bind('<Button-1>',lambda event:self.root.focus_set())
        self.assets=locate_assets()
        self.cache={}
        self.current=None
        self.frame=0
        self.running=True
        self.failure=None
        self.set_expression(initial)
        # Delayed request: allow GNOME to place the window on the remembered
        # monitor BEFORE switching it to fullscreen. A direct fullscreen flag
        # during creation often fullscreened the laptop primary instead.
        if not windowed and (saved is not None or fullscreen):
            self.root.after(950,self._automatic_fullscreen)
        print('[face] GUI WINDOW OPEN. F11 = save current screen + fullscreen; '
              'Esc = windowed; q = quit.', flush=True)
        if saved is None and not fullscreen:
            print('[face] Position the window on your MINI screen; press F11. '
                  'Next startup will try to open there fullscreen automatically.',flush=True)
        if windowed:
            print('[face] --windowed: automatic fullscreen disabled for this launch.',flush=True)
        self.root.after(5,self._animate)

    def _automatic_fullscreen(self):
        try:
            self.root.attributes('-fullscreen',True)
            print('[face] Automatic fullscreen requested on saved screen.',flush=True)
            self.root.after(650,self._check_fullscreen)
        except self.tk.TclError as exc:
            print(f'[face] WARNING: fullscreen request failed: {exc}',flush=True)

    def _check_fullscreen(self):
        try:
            if not bool(self.root.attributes('-fullscreen')):
                print('[face] WARNING: window manager did not accept fullscreen; '
                      'click face and press F11.',flush=True)
        except self.tk.TclError:
            pass

    def toggle_fullscreen(self,event=None):
        if bool(self.root.attributes('-fullscreen')):
            self.root.attributes('-fullscreen',False)
            return
        # Save window coordinates *before* fullscreen; while fullscreen the
        # coordinates can be replaced by the monitor origin and are not useful.
        self.root.update_idletasks()
        x,y=int(self.root.winfo_x()),int(self.root.winfo_y())
        try:
            save_position(x,y)
        except OSError as exc:
            print(f'[face] WARNING: could not remember screen location: {exc}',flush=True)
        self.root.attributes('-fullscreen',True)
        print('[face] Fullscreen enabled; screen calibration saved.',flush=True)

    def exit_fullscreen(self,event=None):
        self.root.attributes('-fullscreen',False)

    def set_expression(self,value):
        name=normalize_expression(value)
        if name is None:
            raise ValueError(f'Invalid face expression: {value!r}')
        if name != self.current:
            self.current=name
            self.frame=0
            self.cache={name:self.cache.get(name,{})}
            print(f'[face] Expression: {name}',flush=True)

    def _get_frame(self,expression,number):
        frames=self.cache.setdefault(expression,{})
        if number in frames:
            return frames[number],number
        file=str(self.assets/(expression+'.gif'))
        try:
            image=self.tk.PhotoImage(file=file,format=f'gif -index {number}')
        except self.tk.TclError:
            if number==0:
                raise RuntimeError(f'Cannot decode GIF: {file}')
            number=0
            image=frames.get(0)
            if image is None:
                image=self.tk.PhotoImage(file=file,format='gif -index 0')
        frames[number]=image
        return image,number

    def request_close(self, reason='requested'):
        """Close at most once, only from the Tk GUI/main thread."""
        if not self.running:
            return
        self.running = False
        print(f'[face] Closing face window ({reason})...', flush=True)
        try:
            self.root.quit()
            self.root.destroy()
        except self.tk.TclError:
            pass

    def _animate(self):
        if not self.running:
            return
        try:
            image,index=self._get_frame(self.current,self.frame)
            self.label.configure(image=image)
            self.label.image=image
            self.frame=index+1
        except Exception as exc:
            print(f'[face] ERROR rendering GIF: {exc}',file=sys.stderr,flush=True)
            self.failure=str(exc)
            self.request_close('GIF rendering error')
            return
        if self.running:
            self.root.after(80,self._animate)

    def schedule(self,function,every_ms=30):
        def tick():
            if not self.running:
                return
            try:
                function()
            except Exception as exc:
                self.failure=str(exc)
                print(f'[face] ERROR in ROS polling: {exc}',file=sys.stderr,flush=True)
                self.request_close('ROS polling error')
                return
            if self.running:
                self.root.after(every_ms,tick)
        self.root.after(every_ms,tick)

    def run(self):
        self.root.mainloop()
        if self.failure:
            raise RuntimeError(self.failure)
