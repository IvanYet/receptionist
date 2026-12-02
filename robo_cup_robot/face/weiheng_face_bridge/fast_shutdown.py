"""Prompt Ctrl+C / SIGTERM shutdown for a Tk GUI on Linux.

A terminal Ctrl+C must close the face window without waiting for tkinter's
C-level mainloop to raise KeyboardInterrupt. The handler only records intent;
all Tk API calls run later on the Tk main thread. On Unix, a self-pipe wakes
Tk's event loop immediately. A 40 ms after() poll is a portable fallback.
"""
from __future__ import annotations
import os
import signal


class TkSignalShutdown:
    """Context manager: Ctrl+C or SIGTERM -> GUI close -> ROS cleanup."""
    def __init__(self, window, poll_ms=40):
        self.window = window
        self.root = window.root
        self.poll_ms = poll_ms
        self.requested = None
        self._handlers = {}
        self._pipe = None
        self._prev_wakeup_fd = -1
        self._wakeup_installed = False
        self._filehandler_installed = False
        self._timer = None

    def _signal(self, signum, _frame):
        # Do NOT interact with Tk from a Python signal handler.
        self.requested = signum

    def _readable(self, _file, _mask):
        if self._pipe is not None:
            try:
                while os.read(self._pipe[0], 4096):
                    pass
            except BlockingIOError:
                pass
            except OSError:
                pass
        self._close_if_requested()

    def _close_if_requested(self):
        if self.requested is not None and self.window.running:
            try:
                name = signal.Signals(self.requested).name
            except ValueError:
                name = str(self.requested)
            self.window.request_close(f'{name} / terminal Ctrl+C or stop')

    def _poll(self):
        self._timer = None
        if not self.window.running:
            return
        self._close_if_requested()
        if self.window.running:
            self._timer = self.root.after(self.poll_ms, self._poll)

    def __enter__(self):
        for signum in (signal.SIGINT, signal.SIGTERM):
            self._handlers[signum] = signal.getsignal(signum)
            signal.signal(signum, self._signal)
        # Tk compiled with Unix filehandler support: wake its blocking event
        # loop as soon as Ctrl+C arrives, even when no callbacks are ready.
        if hasattr(self.root, 'createfilehandler'):
            try:
                read_fd, write_fd = os.pipe()
                self._pipe = (read_fd, write_fd)
                for fd in self._pipe:
                    os.set_blocking(fd, False)
                self.root.createfilehandler(read_fd, self.window.tk.READABLE, self._readable)
                self._filehandler_installed = True
                self._prev_wakeup_fd = signal.set_wakeup_fd(write_fd)
                self._wakeup_installed = True
            except (OSError, ValueError, RuntimeError) as exc:
                print(f'[face] Signal pipe unavailable, using fast Tk poll: {exc}',flush=True)
        self._timer = self.root.after(self.poll_ms, self._poll)
        return self

    def __exit__(self, _type, _value, _tb):
        # Restore the prior signal setup before closing the wakeup pipe.
        if self._wakeup_installed:
            signal.set_wakeup_fd(self._prev_wakeup_fd)
        for signum, handler in self._handlers.items():
            signal.signal(signum, handler)
        if self._timer is not None:
            try:
                self.root.after_cancel(self._timer)
            except Exception:
                pass
        if self._filehandler_installed:
            try:
                self.root.deletefilehandler(self._pipe[0])
            except Exception:
                pass
        if self._pipe is not None:
            for fd in self._pipe:
                try:
                    os.close(fd)
                except OSError:
                    pass
        return False
