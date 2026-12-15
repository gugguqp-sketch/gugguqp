"""실제 CARLA에서 보행자와 Space 입력을 정해진 규칙으로 재현한다."""
import argparse
import contextlib
import json
from pathlib import Path
import sys
from unittest.mock import patch

import carla

import yongam_walker_native
from yongam_busy_intersection import run


class RepeatableWalker:
    def __init__(self, world, walkers, owned, *, initial_yaws, overtake, smooth_camera=False):
        self.world = world
        self.actor = walkers[0]
        self.ego = next(actor for tag, actor in owned if tag == 'A')
        self.space_at = .20 if overtake == 5 else 1.
        self.ready = self.launched = False
        self.zero = self.entry = None

    def controls(self):
        stamp = self.world.get_snapshot().timestamp.elapsed_seconds
        if self.zero is None:
            self.zero = stamp
        now = stamp - self.zero
        if self.entry is None and self.ego.get_location().x < -25.:
            self.entry = now
        self.ready = True
        since_entry = now - self.entry if self.entry is not None else -1.
        speed = 3. if 0. <= since_entry < 1.1 or 4.2 <= since_entry < 5.4 else 0.
        side = 1. if since_entry < 4.2 else -1.
        yield self.actor, carla.WalkerControl(direction=carla.Vector3D(0., side, 0.), speed=speed)

    def take_launch_request(self):
        now = self.world.get_snapshot().timestamp.elapsed_seconds - self.zero
        if not self.launched and now >= self.space_at:
            self.launched = True
            return True
        return False

    def close(self):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--scene', choices=('both', 'rear-bike', 'cross-truck'), default='both')
    parser.add_argument('--road-occupancy', action='store_true')
    parser.add_argument('--presentation-tuning', action='store_true')
    parser.add_argument('--no-record-space', action='store_true')
    args = parser.parse_args()
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'truck-team' / 'scripts'))
    args.output.mkdir(parents=True, exist_ok=False)
    for name in ('rear-bike', 'cross-truck') if args.scene == 'both' else (args.scene,):
        truck = name == 'cross-truck'
        print(name, flush=True)
        out = args.output / name
        with (args.output / (name + '.log')).open('x', encoding='utf-8') as log, contextlib.redirect_stdout(log):
            with patch.object(yongam_walker_native, 'NativeWalker', RepeatableWalker):
                run(out, enter_overtake=True, overtake_seed=7, snow_mode='hybrid', snow_seed=72,
                    manual_crosswalk=True, west_walker=True, rolling=True, truck_occlusion=truck, truck_turn=truck,
                    bike_now=truck, ego_speed=3.5, overtake_kmh=None if truck else 72.,
                    lidar_channels=64 if truck else None,
                    lidar_pps=(320000 if args.presentation_tuning else 256000) if truck else None,
                    record_space=not args.no_record_space, forward_guard=truck, road_occupancy=args.road_occupancy,
                    presentation_tuning=args.presentation_tuning)
        result = json.loads((out / 'summary.json').read_text(encoding='utf-8'))
        print(name, result['outcome'], result.get('space_replay'), flush=True)


if __name__ == '__main__':
    main()
