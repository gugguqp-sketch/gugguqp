"""발표 장면에서 지정된 Space 시각과 밴 앞 보행 입력을 재현한다."""
import argparse
from pathlib import Path

import carla

import yongam_busy_intersection as demo
import yongam_walker_native as native


def replay_walker(space_at):
    class RehearsalWalker:
        def __init__(self, world, walkers, owned, *, initial_yaws, simulation_hz, **options):
            self.walker = walkers[0]
            self.ego = next(actor for name, actor in owned if name == 'A')
            self.camera_pose = native.ManualWalker.camera_pose(self.walker, initial_yaws[0], 27.)
            self.hz = simulation_hz
            self.frame = 0
            self.ready = False
            self.driving = False
            self.launched = False
            self.first_walk = None
            self.request_frame = round(space_at * self.hz) + 1

        def start_camera_measurement(self):
            self.driving = True
            self.frame = 0

        def controls(self):
            self.frame += 1
            if not self.driving:
                self.ready = self.frame >= 21
            elif self.first_walk is None and self.ego.get_location().x < -24.5:
                self.first_walk = self.frame
            command = carla.WalkerControl(speed=0.)
            if self.first_walk is not None:
                elapsed = (self.frame - self.first_walk) / self.hz
                if elapsed < 1.10:
                    command = carla.WalkerControl(carla.Vector3D(0, 1, 0), 3.)
                elif 4.20 <= elapsed < 5.40:
                    command = carla.WalkerControl(carla.Vector3D(0, -1, 0), 3.)
            yield self.walker, command

        def take_launch_request(self):
            if not self.launched and self.request_frame == self.frame:
                self.launched = True
                return True
            return False

        def camera_summary(self, elapsed):
            # 반복 시험에는 조작 창이나 RGB 수신기가 없다.
            return None

        def close(self):
            pass

    return RehearsalWalker


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--space', type=float, required=True, help='주행 시작 후 Space 입력 시각(초)')
    args = parser.parse_args()
    if not 0 <= args.space < 45:
        parser.error('--space는 0 이상 45 미만이어야 합니다')
    if args.output.exists():
        parser.error('새 출력 경로를 지정해 기존 주행 기록을 보존하세요')
    native.NativeWalker = replay_walker(args.space)
    demo.run(args.output, rolling=True, enter_overtake=True, overtake_seed=7, snow_mode='hybrid',
             snow_seed=72, manual_crosswalk=True, truck_occlusion=True, lidar_channels=64,
             lidar_pps=220000, ego_speed=3.5, truck_turn=True, west_walker=True, bike_now=True,
             road_occupancy=True, presentation_tuning=True, bike_close_start=True,
             flow_lanes=True, paint_lanes=True, simulation_hz=20)


if __name__ == '__main__':
    main()
