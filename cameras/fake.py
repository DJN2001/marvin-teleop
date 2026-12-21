"""A synthetic camera (moving bar, frame number) for the GUI demo and the tests: no hardware."""
import time

import numpy as np

from .base import Camera


class FakeCamera(Camera):
    kind = 'fake'

    def _open(self):
        self.n = 0
        self.next_at = time.monotonic()
        seed = sum(map(ord, self.name)) % 255
        self.base = np.full((self.height, self.width, 3), (seed, 80, 255-seed), dtype=np.uint8)
        self.fake = {'auto': True, 'exposure': 156, 'gain': 16}

    def _control_info(self):
        info = {'auto': self.fake['auto'], 'exposure': (1, 10000, 1, self.fake['exposure'])}
        if 'gain' not in self.unsupported:
            info['gain'] = (0, 128, 1, self.fake['gain'])
        return info

    def _apply_controls(self):
        self.fake.update({k: v for k, v in self.controls.items() if k in self.fake})

    def _grab(self):
        wait = self.next_at-time.monotonic()
        if wait > 0:
            time.sleep(wait)
        self.next_at = max(self.next_at+1/self.fps, time.monotonic()-1/self.fps)
        image = self.base.copy()
        if not self.fake['auto']:                       # a darker / brighter picture, like a real exposure change
            image = np.clip(image.astype(np.float32)*(self.fake['exposure']/156), 0, 255).astype(np.uint8)
        x = (self.n*8) % self.width
        image[:, x:x+20] = 255
        image[(self.n % self.height), :] = 0
        self.n += 1
        return image
