"""통합장면 시험 전용: validation_input.py 와 같되 Space 를 여러 번(space_frames) 누른다."""
import json, os, runpy, sys, time
sys.path.insert(0, "<경로>/gugguqp/3-최종/2026-12-15_통합장면/lidar-fusion/scripts")
import yongam_walker_native as native
import validation_input as vi

class TwoSpace(vi.ScenarioInput):
    def poll(self):
        super().poll()
        self.launch_count = sum(1 for f in self.case['space_frames'] if self.tick >= f)

if __name__ == '__main__':
    native.NativeWalker = TwoSpace
    sys.argv = sys.argv[1:]
    runpy.run_path(sys.argv[0], run_name='__main__')
