import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from yongam_monitor_analysis import focus_metrics,ReactionTimeline
from yongam_telemetry import Telemetry
from yongam_distance_baseline import DistanceCrossingGuard
from yongam_pedestrian_guard import RapidRetreatGuard,RetreatGuard,configured_crossing_guard
import serve_yongam_monitor as server
from yongam_experiments import configuration,aggregate,run,metrics
from yongam_entry_guard import EntryGuard
from yongam_lidar_follow import WestLidar
from verify_yongam_flow import adapt_walker_criteria


class Tests(unittest.TestCase):
    def test_focus_uses_only_selected_tracker_and_marks_uncertain_velocity(self):
        track=dict(id=2,lo=[9.,-1.,0.],hi=[11.,1.,2.],vx=0.,vy=0.,hits=5,age_s=0.,observed=True)
        ego=dict(x=0.,y=0.,yaw=0.,speed_m_s=3.)
        self.assertIsNone(focus_metrics(ego,[track],[9]))
        data=focus_metrics(ego,[track],[2]);self.assertEqual(data['closing_m_s'],3.)
        uncertain=focus_metrics(ego,[dict(track,observed=False)],[2]);self.assertIsNone(uncertain['closing_m_s'])

    def test_reaction_times_follow_control_frames_not_display_clock(self):
        t=ReactionTimeline();risk=dict(active=True,kind='turn',label='추월 위험',ids=[2])
        for now,brake,speed,active,throttle in [(1.,0.,3.,True,0.),(1.033,1.,3.,True,0.),(1.6,1.,0.,True,0.),(2.,0.,0.,False,.4),(2.2,0.,.5,False,.4)]:
            t.update(dict(sim_s=now,brake=brake,speed_m_s=speed,throttle=throttle),dict(risk,active=active))
        e=t.report()[0];self.assertAlmostEqual(e['brake_latency_s'],.033);self.assertEqual(e['stopped_at'],1.6);self.assertAlmostEqual(e['resume_latency_s'],.2)

    def test_finished_history_keeps_sensor_and_evaluation_separate(self):
        with tempfile.TemporaryDirectory() as temp:
            p=Path(temp);m=Telemetry(p,period=0,live_path=p/'live.json')
            m.configure(sensor=dict(channels='32'),route=[dict(x=0,y=0)])
            m.publish(dict(frame=1,sim_s=1.,speed_m_s=2.),[],[],[],0,decision=dict(active=False,ids=[]),evaluation=dict(min_body_gap_m=2.))
            m.close('완료',result=dict(collisions=[],errors=[],whole_sim_s=2.))
            saved=json.loads((p/'monitor-history.json').read_text());self.assertEqual(len(saved['history']),1)
            self.assertNotIn('points',saved['history'][0]);self.assertEqual(saved['latest']['evaluation']['collisions'],0)
            self.assertTrue((p/'reaction-timeline.json').is_file())

    def test_stopline_evaluation_is_retained_after_leaving_waiting_segment(self):
        with tempfile.TemporaryDirectory() as temp:
            p=Path(temp);m=Telemetry(p,period=0,live_path=p/'live.json')
            m.publish(dict(frame=1),[],[],[],0,evaluation=dict(stop_line_gap_m=.1))
            m.publish(dict(frame=2),[],[],[],0,evaluation=dict(stop_line_gap_m=None))
            self.assertEqual(m.evaluation['min_stop_line_gap_m'],.1);self.assertFalse(m.evaluation['stop_line_violation'])
            m.close('완료')

    def test_archive_rejects_traversal_and_only_opens_finished_records(self):
        with tempfile.TemporaryDirectory() as temp:
            p=Path(temp);run=p/'sample';run.mkdir();(run/'monitor-history.json').write_text('{}')
            with patch.object(server,'RESULTS',p):
                self.assertEqual(server.archive('sample'),run)
                for name in ('../sample','/tmp','sample/other','missing'):
                    with self.assertRaises(ValueError):server.archive(name)

    def test_baseline_uses_current_corridor_while_current_can_anticipate_entry(self):
        current=RapidRetreatGuard();baseline=DistanceCrossingGuard();ego=dict(x=0.,speed=3.)
        a=dict(id=1,lo=[-10.,-4.,.3],hi=[-9.5,-3.5,1.],vx=0.,vy=1.,hits=5,age_s=0.,observed=True)
        b=dict(a,lo=[-10.,-3.45,.3],hi=[-9.5,-2.95,1.])
        current.update(0.,ego,[a]);baseline.update(0.,ego,[a])
        self.assertTrue(current.update(.55,ego,[b])['stop'])
        self.assertFalse(baseline.update(.55,ego,[b])['stop'])

    def test_experiment_configuration_does_not_change_shared_initial_conditions(self):
        base=dict(walker=dict(enabled=True,trigger_A_x=-53.),vehicles={'M':dict(shift_m_s=6.5)})
        a=configuration(base,'early-ped','distance',1)
        self.assertEqual(base['walker']['trigger_A_x'],-53.)
        self.assertEqual(a['vehicles'],base['vehicles']);self.assertEqual(a['walker']['trigger_A_x'],-51.5)

    def test_comparison_keeps_failed_attempts_and_unexecuted_count(self):
        records=[dict(case='nominal',method='current',completed=True,whole_sim_s=10.),dict(case='nominal',method='current',completed=False,whole_sim_s=None)]
        data=aggregate(records,4);g=data['groups'][0]
        self.assertEqual((data['attempted'],data['unexecuted'],g['failed']),(2,2,1));self.assertEqual(g['whole_sim_s']['n'],1)

    def test_ablation_removes_one_function_and_preserves_scene(self):
        base=json.loads((Path(__file__).resolve().parents[1]/'configs/yongam/complete-signal-v20.json').read_text())
        for case,key in [('no-occlusion','occlusion_enabled'),('no-early-response','responsive_walker_guard')]:
            cfg=configuration(base,case,'current',1)
            self.assertFalse(cfg[key]);self.assertEqual(cfg['vehicles'],base['vehicles'])
            self.assertEqual(cfg['walker'],base['walker'])
            changed={k for k in cfg if cfg[k]!=base.get(k)}
            self.assertEqual(changed,{'experiment',key})
            with self.assertRaises(ValueError):configuration(base,case,'distance',1)

    def test_early_response_ablation_keeps_same_return_confirmation_time(self):
        current=configured_crossing_guard(True,.2);removed=configured_crossing_guard(False,.2)
        self.assertIsInstance(current,RapidRetreatGuard);self.assertIsInstance(removed,RetreatGuard)
        self.assertNotIsInstance(removed,RapidRetreatGuard)
        self.assertEqual(current.clear_hold_s,removed.clear_hold_s)
        for responsive in (True,False):
            with self.assertRaises(ValueError):configured_crossing_guard(responsive,.1)

    def test_plan_accepts_relative_output_and_preserves_counterbalanced_order(self):
        root=Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory(dir=root/'results') as temp:
            out=Path(temp)/'plan'
            run(out.relative_to(root),root/'configs/yongam/complete-signal-v20.json',2,['nominal'],['current','distance'],False)
            plan=json.loads((out/'plan.json').read_text())['trials']
            self.assertEqual([x['name'] for x in plan],['nominal-current-r1','nominal-distance-r1','nominal-distance-r2','nominal-current-r2'])

    def test_distance_baseline_reacts_to_a_new_hazard_after_first_release(self):
        g=DistanceCrossingGuard();ego=dict(x=0.,speed=3.)
        t=dict(id=2,lo=[-10.,-2.,0.],hi=[-9.,-1.,2.],vx=0.,vy=0.,hits=4,age_s=0.,observed=True)
        self.assertTrue(g.update(0.,ego,[t])['stop']);g.update(.1,ego,[])
        self.assertFalse(g.update(1.2,ego,[])['stop'])
        self.assertTrue(g.update(2.,ego,[dict(t,id=3)])['stop'])

    def test_empty_entry_needs_fresh_continuous_near_line_observations(self):
        g=EntryGuard(stop_front_y=20.3,empty_confirmation_s=.6);ego=dict(x=1.65,y=24.,speed=2.)
        self.assertFalse(g.update(0.,ego,[],4.)['allowed'])
        self.assertFalse(g.update(.7,ego,[],4.,observation_valid=False)['allowed'])
        self.assertFalse(g.update(.8,ego,[],4.)['allowed'])
        self.assertTrue(g.update(1.41,ego,[],4.)['allowed']);self.assertTrue(g.empty_confirmed)

    def test_approaching_candidate_prevents_empty_entry_release(self):
        g=EntryGuard(stop_front_y=20.3,empty_confirmation_s=.6);ego=dict(x=1.65,y=24.,speed=2.)
        g.update(0.,ego,[],4.)
        t=dict(id=1,lo=[-2.5,-18.,0.],hi=[-1.,-16.,2.],vx=0.,vy=5.,hits=4,observed=True)
        self.assertFalse(g.update(.61,ego,[t],4.)['allowed']);self.assertTrue(g.seen)

    def test_sensor_quality_trials_change_only_requested_sensor_and_record_seed(self):
        base=dict(walker=dict(enabled=True,trigger_A_x=-53.),vehicles={'M':dict(shift_m_s=6.5)})
        cfg=configuration(base,'noise-2cm','current',2)
        self.assertEqual(cfg['vehicles'],base['vehicles']);self.assertEqual(cfg['walker'],base['walker'])
        self.assertEqual(cfg['lidar_noise_stddev'],.02);self.assertEqual(cfg['sensor_seed'],731002)
        self.assertNotIn('lidar_noise_stddev',base)

    def test_weak_track_origin_is_retained_without_backdating_confirmation(self):
        g=EntryGuard(remember_unconfirmed=True);ego=dict(x=1.65,y=24.,speed=2.)
        weak=dict(id=1,lo=[-2.5,-1.,0.],hi=[-1.,1.,2.],vx=0.,vy=0.,hits=1,observed=True)
        g.update(0.,ego,[weak],4.);self.assertFalse(g.seen)
        confirmed=dict(weak,lo=[-2.5,1.,0.],hi=[-1.,3.,2.],vy=6.,hits=5)
        g.update(.5,ego,[confirmed],4.);self.assertTrue(g.seen);self.assertEqual(g.first_seen_at,.5)

    def test_initial_association_velocity_does_not_leak_into_unconfirmed_control(self):
        def detection(y):return dict(centroid_m=[-1.65,y,1.],bounds_min_m=[-2.5,y-2.,.3],bounds_max_m=[-1.,y+2.,2.],point_count=20,nearest_return_m=0.)
        improved=WestLidar(roi=(-8.,8.,-55.,50.),max_velocity=10.,bootstrap_association=True)
        old=WestLidar(roi=(-8.,8.,-55.,50.),max_velocity=10.)
        for sensor in (improved,old):
            with patch('yongam_lidar_follow.groups',side_effect=[[detection(-3.)],[detection(-2.)],[detection(0.)],[detection(1.)]]):
                sensor.ingest_points(0.,[]);sensor.ingest_points(.1,[])
                self.assertTrue(all(t['vy']==0. for t in sensor.tracks))
                sensor.ingest_points(.3,[])
                if sensor is improved:self.assertEqual(next(t for t in sensor.tracks if t['observed'])['id'],1)
                else:self.assertNotEqual(next(t for t in sensor.tracks if t['observed'])['id'],1)
                sensor.ingest_points(.4,[])
        self.assertTrue(improved.tracks[0]['velocity_confirmed']);self.assertAlmostEqual(improved.tracks[0]['vy'],10.)

    def test_unreached_pedestrian_segment_is_not_counted_as_no_false_stop(self):
        with tempfile.TemporaryDirectory() as temp:
            p=Path(temp);s=dict(scenario_config=dict(experiment=dict(case='no-ped',method='distance',repeat=1),walker=dict(enabled=False)),
                status='실패',errors=['안전중단'],collisions=[],actor_ids_before=[1],actor_ids_after=[1],settings_before={},settings_after={})
            (p/'summary.json').write_text(json.dumps(s));(p/'vehicles.csv').write_text('vehicle,sim_s,x,speed_m_s\nA,1.,0.,0.\n')
            data=metrics(p);self.assertIsNone(data['no_ped_false_crossing_stop']);self.assertFalse(data['reached_pedestrian_region'])

    def test_no_pedestrian_verification_skips_only_nonexistent_return_events(self):
        criteria=dict(previous_full_scenario_passed=True,return_confirmed_before_release=False,faster_relaunch=False)
        s=dict(scenario_config=dict(walker=dict(enabled=False)),crossing_guard=dict(stop_at=None,resume_at=None))
        checked,na=adapt_walker_criteria(criteria,s,[dict(W_guard_stop='False')])
        self.assertTrue(all(checked.values()));self.assertEqual(len(na),2)
        s['crossing_guard']['stop_at']=1.;self.assertFalse(adapt_walker_criteria(criteria,s,[])[0]['no_crossing_stop_when_walker_disabled'])
        s['scenario_config']['walker']['enabled']=True
        self.assertEqual(adapt_walker_criteria(criteria,s,[])[0],criteria)

if __name__=='__main__':unittest.main()
