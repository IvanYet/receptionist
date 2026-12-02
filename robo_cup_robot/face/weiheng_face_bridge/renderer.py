"""Pygame renderer: plays the original bundled GIFs on ONE selected monitor.

All SDL/Pygame window operations happen on the main thread. ROS callbacks can be
processed in that same thread between animation frames (see face_node.py).
"""

from __future__ import annotations

from bisect import bisect_right
from pathlib import Path
import time

from .protocol import EXPRESSIONS, normalize_expression


def locate_assets():
    """Find assets in an installed ament package, or next to this source tree."""
    source_assets = Path(__file__).resolve().parents[1] / 'assets'
    if all((source_assets / (name + '.gif')).is_file() for name in EXPRESSIONS):
        return source_assets
    try:
        from ament_index_python.packages import get_package_share_directory
        assets = Path(get_package_share_directory('weiheng_face_bridge')) / 'assets'
        if all((assets / (name + '.gif')).is_file() for name in EXPRESSIONS):
            return assets
    except (ImportError, LookupError, FileNotFoundError):
        pass
    raise FileNotFoundError('Missing bundled smile.gif, normal.gif, sleep.gif. Re-copy the entire package.')


def list_displays():
    """Print available SDL displays; useful before selecting the mini HDMI panel."""
    import pygame
    pygame.display.init()
    try:
        count = pygame.display.get_num_displays()
        sizes = pygame.display.get_desktop_sizes()
        print('SDL display count:', count)
        for index in range(count):
            print(f'Display {index}: {sizes[index][0]} x {sizes[index][1]}')
        print('IMPORTANT: SDL display order may differ from Ubuntu Settings numbering.')
        print('If the count is wrong on Wayland, see docs/TROUBLESHOOTING.md.')
    finally:
        pygame.display.quit()


class Animation:
    def __init__(self, path, pygame):
        from PIL import Image
        self.frames = []
        self.ends = []
        total = 0.0
        with Image.open(path) as image:
            for idx in range(getattr(image, 'n_frames', 1)):
                image.seek(idx)
                rgb = image.convert('RGB')
                surface = pygame.image.fromstring(rgb.tobytes(), rgb.size, 'RGB').convert()
                # The files use 80 ms frames; read actual timings rather than assuming.
                duration_ms = image.info.get('duration', 80)
                duration_s = max(0.02, float(duration_ms or 80) / 1000.0)
                total += duration_s
                self.ends.append(total)
                self.frames.append(surface)
        if not self.frames:
            raise ValueError(f'GIF has no frames: {path}')
        self.total_duration = total

    def frame_at(self, elapsed):
        offset = elapsed % self.total_duration
        index = min(len(self.frames) - 1, bisect_right(self.ends, offset))
        return index, self.frames[index]


class FaceRenderer:
    def __init__(self, *, display_index=1, windowed=False, window_size=(800, 480), fps=30):
        import pygame
        self.pg = pygame
        pygame.display.init()
        self.display_count = pygame.display.get_num_displays()
        self.display_index = int(display_index)
        if not 0 <= self.display_index < self.display_count:
            pygame.display.quit()
            raise RuntimeError(
                f'Requested display {self.display_index}, but SDL sees only {self.display_count} displays. '
                'Refusing to open on the laptop by accident. Use --list-displays.'
            )
        flags = 0 if windowed else pygame.FULLSCREEN
        size = tuple(window_size) if windowed else (0, 0)
        try:
            self.screen = pygame.display.set_mode(size, flags, display=self.display_index)
        except Exception:
            pygame.display.quit()
            raise
        pygame.display.set_caption('Wei Heng RoboCup — Yellow Face')
        self.width, self.height = self.screen.get_size()
        self.animations = {}
        try:
            root = locate_assets()
            for expression in EXPRESSIONS:
                self.animations[expression] = Animation(root / (expression + '.gif'), pygame)
        except Exception:
            pygame.display.quit()
            raise
        self.current = None
        self.started = 0.0
        self.last_rendered = None
        self.cached_scaled = None
        self.running = True
        self.clock = pygame.time.Clock()
        self.fps = max(5, min(int(fps), 60))
        print(f'[face] fullscreen={not windowed}, selected SDL display={display_index}, '
              f'window={self.width}x{self.height}', flush=True)

    def set_expression(self, expression):
        chosen = normalize_expression(expression)
        if chosen is None:
            raise ValueError(f'Unknown expression: {expression!r}')
        if chosen != self.current:
            self.current = chosen
            self.started = time.monotonic()
            self.last_rendered = None
            print(f'[face] switched to {chosen}', flush=True)

    def update(self):
        """Run one frame of GUI events and draw, returning False if user quits."""
        pg = self.pg
        for event in pg.event.get():
            if event.type == pg.QUIT:
                self.running = False
            elif event.type == pg.KEYDOWN and event.key in (pg.K_ESCAPE, pg.K_q):
                self.running = False
        if not self.running:
            return False
        if self.current is None:
            self.set_expression('smile')
        frame_index, frame = self.animations[self.current].frame_at(time.monotonic() - self.started)
        key = (self.current, frame_index)
        if key != self.last_rendered:
            frame_w, frame_h = frame.get_size()
            scale = min(self.width / frame_w, self.height / frame_h)
            scaled_size = (max(1, round(frame_w * scale)), max(1, round(frame_h * scale)))
            if scaled_size == frame.get_size():
                fitted = frame
            else:
                fitted = pg.transform.smoothscale(frame, scaled_size)
            self.screen.fill((0, 0, 0))
            self.screen.blit(fitted, ((self.width - scaled_size[0]) // 2, (self.height - scaled_size[1]) // 2))
            pg.display.flip()
            self.last_rendered = key
        self.clock.tick(self.fps)
        return True

    def close(self):
        self.pg.display.quit()
