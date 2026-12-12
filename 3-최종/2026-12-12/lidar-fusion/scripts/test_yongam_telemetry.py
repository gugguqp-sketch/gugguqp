"""표시용 샘플링이 제어 입력을 바꾸지 않고 기록을 온전히 남기는지 검사."""
import json
from pathlib import Path
import tempfile
import unittest
from yongam_telemetry import snapshot,Telemetry

class Tests(unittest.TestCase):
    def test_display_sampling_keeps_control_cloud_and_tracks_unchanged(self):
        points=[(i,1.,2.) for i in range(2000)];track=dict(id=4,lo=[1,2,0],hi=[2,3,2],vx=1,vy=0,hits=5)
        row=dict(frame=2,sim_s=1.,x=0,y=0,yaw=0,speed_m_s=3.,target_speed_m_s=4.)
        data=snapshot(row,points,[track],[],0,'test')
        self.assertLessEqual(len(data['points']),600);self.assertEqual(len(points),2000)
        data['tracks'][0]['lo'][0]=-100
        self.assertEqual(track['lo'][0],1)
        self.assertEqual(data['sources']['radar'],'미사용')
        self.assertIsNone(data['observed_lead_gap_m'])

    def test_atomic_snapshot_and_finished_archive_are_valid_json(self):
        with tempfile.TemporaryDirectory() as temp:
            p=Path(temp);out=p/'trial';out.mkdir();live=p/'live'/'current.json'
            publisher=Telemetry(out,period=0,live_path=live)
            publisher.publish(dict(frame=1,sim_s=1.,speed_m_s=2.),[(1,2,3)],[],[],0)
            self.assertEqual(json.loads(live.read_text())['ego']['speed_m_s'],2.)
            report=publisher.close('완료')
            self.assertTrue(json.loads(live.read_text())['finished']);self.assertEqual(report['samples'],1)
            self.assertEqual(len((out/'telemetry.jsonl').read_text().splitlines()),1)
            self.assertTrue((out/'telemetry-latest.json').is_file())
            self.assertFalse(live.with_suffix('.tmp').exists())

    def test_display_events_exclude_trial_truth_and_survive_parking_handoff(self):
        with tempfile.TemporaryDirectory() as temp:
            p=Path(temp);publisher=Telemetry(p,period=0,live_path=p/'live.json')
            events=[dict(event='시험 관리 W 출발',sim_s=1.,W_pose={'x':10}),
                    dict(event='일반 라이다 횡단 위험 정지',sim_s=2.,W_pose={'x':10})]
            publisher.publish(dict(frame=1),[],[],[],0,events)
            publisher.publish(dict(frame=2),[],[],[],0)
            self.assertEqual(publisher.latest['events'],[dict(event='일반 라이다 횡단 위험 정지',sim_s=2.)])
            publisher.close('완료')

if __name__=='__main__':unittest.main()
