"""기존 센서/제어 값의 표시 사본. 차량/센서 생성이나 world.tick을 하지 않는다."""
import json
import math
import os
import time
from pathlib import Path
from lidar_display_box import observed_boxes
from yongam_monitor_analysis import ReactionTimeline,focus_metrics,slim

ROOT=Path(__file__).resolve().parents[1]
LIVE_PATH=ROOT/'results/live-monitor/telemetry.json'


def snapshot(row,points,tracks,route,index,run_id,events=(),maximum_points=600,*,
             projection_time=None,focus_ids=(),compact_boxes=False):
    # 표시를 위해서만 점군을 간추린다. 제어기는 원래 점군을 그대로 사용한다.
    stride=max(1,math.ceil(len(points)/maximum_points))
    displayed_tracks = []
    for track in tracks:
        item = dict(id=track['id'], lo=list(track['lo']), hi=list(track['hi']))
        item.update({key: track.get(key) for key in ('vx','vy','hits','observed','age_s',
                                                     'velocity_confirmed','speed_cap','saturated')})
        if 'display_box' in track:
            item['display_boxes'] = observed_boxes(track, projection_time, track['id'] in focus_ids, compact_boxes)
        displayed_tracks.append(item)
    return dict(schema=1,mode='live',run_id=run_id,wall_epoch_s=time.time(),finished=False,
        frame=row.get('frame'),sim_s=row.get('sim_s'),ego={k:row.get(k) for k in ('x','y','z','yaw','speed_m_s','target_speed_m_s','throttle','brake','steer')},
        phase=row.get('state','준비'),reason=row.get('sensor_reason',''),sensor_age_s=row.get('lidar_age_s'),
        observed_lead_gap_m=row.get('sensor_gap_m'),points=[list(p[:3]) for p in points[::stride][:maximum_points]],
        tracks=displayed_tracks,
        route=[[p['x'],p['y']] for p in route[max(0,index-12):index+160:3]],
        events=[{k:e[k] for k in ('event','sim_s','speed_m_s') if k in e}
                for e in events if e.get('event','').startswith(('일반 라이다','라이다 '))][-4:],
        sources=dict(points='일반 LiDAR 측정(표시만 간추림)',tracks='센서 검출 후보·추적 ID',ego='시뮬레이터 자기 차량 상태',
                     signal='CARLA 신호 API/지도',camera='미사용',radar='미사용',v2x='미사용'))


class Telemetry:
    def __init__(self,out,period=.2,live_path=LIVE_PATH):
        self.out=Path(out);self.path=Path(live_path);self.path.parent.mkdir(parents=True,exist_ok=True)
        self.period=period;self.last=-1e9;self.latest=None;self.count=0;self.errors=[];self.elapsed=0.
        self.log=(self.out/'telemetry.jsonl').open('x')
        self.history=[];self.timeline=ReactionTimeline();self.metadata=dict(sensor={},overview_routes=[],stop_lines=[])
        self.evaluation={};self.decision={}

    def configure(self,sensor=None,route=None,stop_line=None,scenario=None):
        if sensor is not None:self.metadata['sensor']=dict(sensor)
        if scenario is not None:self.metadata['scenario']=dict(scenario)
        if route:self.metadata['overview_routes'].append([[p['x'],p['y']] for p in route[::8]])
        if stop_line is not None:self.metadata['stop_lines'].append(dict(axis='y',value=stop_line))

    def publish(self,row,points,tracks,route,index,events=None,decision=None,evaluation=None,*,projection_time=None,extra=None):
        # 표시 주기와 별개로 제어 프레임마다 반응 시각 기록. 제어기는 읽지 않는다.
        self.decision=dict(decision or {})
        if evaluation is not None:
            prior=self.evaluation.get('min_stop_line_gap_m')
            gap=evaluation.get('stop_line_gap_m')
            minimum=prior if gap is None else gap if prior is None else min(prior,gap)
            self.evaluation=dict(evaluation,min_stop_line_gap_m=minimum,stop_line_violation=None if minimum is None else minimum<-.05)
        self.timeline.update(row,self.decision)
        now=time.monotonic()
        # 판단 상태가 바뀌는 순간은 바로, 위험 판단 중에는 두 배로 자주 표시 (평소 0.2초, 위험 중 0.1초)
        state=(self.decision.get('kind'),bool(self.decision.get('active')),self.decision.get('mode'),self.decision.get('turn_stage'))
        changed=state!=getattr(self,'_last_state',None);self._last_state=state
        period=self.period/2 if self.decision.get('active') else self.period
        if not changed and now-self.last<period:return
        self.last=now
        start=time.perf_counter()
        try:
            if callable(points):points=points()
            if events is None:events=self.latest.get('events',[]) if self.latest else []
            value=snapshot(row,points,tracks,route,index,self.out.name,events,
                           projection_time=projection_time, focus_ids=self.decision.get('ids',()),
                           compact_boxes=self.metadata.get('scenario',{}).get('snow_point_support',False))
            value.update(decision=self.decision,focus=focus_metrics(value['ego'],tracks,self.decision.get('ids',[])) if value['ego'].get('x') is not None else None,
                         evaluation=self.evaluation,timeline=self.timeline.report(),metadata=self.metadata,
                         processing=dict(publications=self.count,lidar_dropped=self.evaluation.get('lidar_dropped',0)))
            # 선택 표시층(예: 흐름 차선). 제어기는 읽지 않는다.
            if extra:value.update(extra)
            self.write(value);self.log.write(json.dumps(value,ensure_ascii=False,separators=(',',':'))+'\n')
            self.history.append(slim(value))
            self.latest=value;self.last=now;self.count+=1
        except (OSError,TypeError,ValueError) as e:
            self.errors.append(str(e))
        self.elapsed+=time.perf_counter()-start

    def write(self,value):
        temp=self.path.with_suffix('.tmp')
        temp.write_text(json.dumps(value,ensure_ascii=False,separators=(',',':')))
        os.replace(temp,self.path)

    def close(self,status,result=None,*,evaluation=None):
        if self.latest is not None:
            value=dict(self.latest,finished=True,phase=status,wall_epoch_s=time.time(),
                       evaluation=dict(self.evaluation),timeline=self.timeline.report())
            if result is not None:
                value['evaluation'].update(status=status,collisions=len(result.get('collisions',[])),errors=len(result.get('errors',[])),
                    whole_sim_s=result.get('whole_sim_s'),min_body_gap_m=result.get('min_body_gap_m'),
                    min_A_child_gap_m=result.get('min_A_child_gap_m'),max_rear_error_m=result.get('max_rear_error_m'))
                value['evaluation']['failure_reason']=next((line for error in reversed(result.get('errors',[])) for line in reversed(error.splitlines()) if line.strip()),None)
            if evaluation is not None:
                value['evaluation'].update(evaluation)
            try:
                self.write(value);(self.out/'telemetry-latest.json').write_text(json.dumps(value,ensure_ascii=False))
                (self.out/'monitor-history.json').write_text(json.dumps(dict(latest=value,history=self.history),ensure_ascii=False))
                (self.out/'reaction-timeline.json').write_text(json.dumps(self.timeline.report(),ensure_ascii=False,indent=2))
            except OSError as e:self.errors.append(str(e))
        try:self.log.close()
        except OSError as e:self.errors.append(str(e))
        return dict(samples=self.count,display_hz=1/self.period if self.period>0 else None,display_hz_during_risk=2/self.period if self.period>0 else None,publication_wall_s=self.elapsed,errors=self.errors,
                    source='센서 판단 사본과 평가 전용 수치를 별도 표시. 별도 센서·차량 제어 없음.')
