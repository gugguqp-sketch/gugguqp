"""반복 시험 전용. GTK 입력을 대체하고 실제 NativeWalker.controls와 차량 제어는 유지한다."""
import json
import os
from pathlib import Path
import runpy
import sys
import time

import yongam_walker_native as native


class ScenarioInput(native.NativeWalker):
    def __init__(self, world, walkers, owned, **options):
        self.ego = next(actor for label, actor in owned if label == "A")
        self.tick = -40
        self.walk_at = None
        self.case = json.loads(os.environ['VALIDATION_CASE'])
        super().__init__(world, walkers, owned, **options)

    def start_camera_measurement(self):
        super().start_camera_measurement()
        self.tick = 0

    def poll(self):
        super().poll()
        self.tick += 1
        self.ready = self.tick >= 0
        self.view[0] = (0., 27.)
        self.launch_count = int(self.case['space_frame'] > 0 and self.tick >= self.case['space_frame'])
        forward = 0
        run = self.case['run']
        trigger = self.case['walker_x_trigger']
        if self.tick > 0 and trigger is not None:
            if self.walk_at is None and self.ego.get_location().x <= trigger:
                self.walk_at = self.tick
            if self.walk_at is not None:
                elapsed = self.tick - self.walk_at
                steps = 9 if run else 18
                if elapsed < steps:
                    forward = 1
                elif steps + 10 <= elapsed < steps * 2 + 10:
                    forward = -1
        self.latest = (time.monotonic(), (0, forward, run))


if __name__ == '__main__':
    native.NativeWalker = ScenarioInput
    sys.argv = sys.argv[1:]
    runpy.run_path(sys.argv[0], run_name='__main__')
