"""T910 신호 제어 시연. CARLA 실제 신호 상태를 읽으며 영상 인식은 아니다.

신호 운영과 차량의 정지선 속도 제한을 분리한다. 앞차/보행자 판단은 기존
라이다 제어가 담당하며 녹색도 그 판단의 속도 상한을 올리지 않는다.
"""
import math
import carla


def bind_lights(world,expected):
    """native ID가 없는 신호는 상태 제어를 보장할 수 없으므로 사용하지 않는다."""
    lights={};binding={}
    for actor in world.get_actors().filter('traffic.traffic_light'):
        sid=actor.get_opendrive_id()
        if not sid or sid not in expected or sid in lights:
            raise RuntimeError('미등록/예상 밖/중복 native 신호 ID: '+repr(sid))
        lights[sid]=actor;binding[sid]=dict(actor_id=actor.id,source='native_opendrive_id')
    if set(lights)!=expected or len({a.id for a in lights.values()})!=len(expected):raise RuntimeError('신호등 1:1 대응 실패')
    return lights,binding


class TSignal:
    def __init__(self,world,cfg):
        self.world=world;self.cfg=cfg;self.events=[];self.rows=[];self.low=None;self.transition=None;self.stage=None
        expected={'91001','91002','91003','91004'} if cfg.get('right_green_signal') else {'91001','91002','91003'}
        self.lights,self.signal_binding=bind_lights(world,expected)
        self.original={sid:(a.get_state(),a.is_frozen()) for sid,a in self.lights.items()}
        for a in self.lights.values():a.freeze(True)
        self.stop_x=world.get_map().get_waypoint_xodr(4,-1,cfg['stop_s']).transform.location.x
        # 실제 도로 위 시각 정지선. 차체 판단은 지도 정지선 좌표를 사용한다.
        for k in range(7):
            x=self.stop_x+k*.05
            world.debug.draw_line(carla.Location(x=x,y=-6.5,z=.035),carla.Location(x=x,y=-.35,z=.035),.055,carla.Color(1,1,1),0,True)
        self._set('CROSS_GREEN',0.)

    def _set(self,stage,now):
        self.stage=stage
        green=stage=='EGO_GREEN'
        self.lights['91001'].set_state(carla.TrafficLightState.Green if green else carla.TrafficLightState.Red)
        for sid in ('91002','91003'):
            self.lights[sid].set_state(carla.TrafficLightState.Green if stage=='CROSS_GREEN' else carla.TrafficLightState.Yellow if stage=='CROSS_YELLOW' else carla.TrafficLightState.Red)
        if self.cfg.get('right_green_signal'):
            right_green=getattr(self,'right_clear',False) and stage not in ('CROSS_YELLOW','ALL_RED')
            self.lights['91004'].set_state(carla.TrafficLightState.Green if right_green else carla.TrafficLightState.Red)
        e=dict(event='T910 신호 변경',sim_s=now,stage=stage)
        self.events.append(e);print(f'{now:.1f}초: T910 {stage}',flush=True)

    def update(self,now,ego,poly,*,cross_clear=True):
        gap=min(p[0] for p in poly)-self.stop_x
        approaching=self.stop_x<ego['pose']['x']<-80 and abs(ego['pose']['y'])<3.5
        if self.stage=='CROSS_GREEN':
            if approaching and 0<gap<18 and ego['speed']<.1:
                if self.low is None:self.low=now
                if now-self.low>=self.cfg['stopped_hold_s']:
                    self.transition=now;self._set('CROSS_YELLOW',now)
            else:self.low=None
        elif self.stage=='CROSS_YELLOW' and now-self.transition>=self.cfg['cross_yellow_s']:
            self.transition=now;self._set('ALL_RED',now)
        elif self.stage=='ALL_RED' and now-self.transition>=self.cfg['all_red_s'] and cross_clear:
            self._set('EGO_GREEN',now)

    def limit(self,now,name,state,selected,poly,desired):
        light=str(self.lights['91001'].get_state())
        applies=selected['road_id']==4 and selected['s']>70 and math.cos(math.radians(state['pose']['yaw']))<-.7
        gap=min(p[0] for p in poly)-self.stop_x
        target=desired
        if applies and light!='Green':
            if gap<-.05:raise RuntimeError(name+' T910 적색 정지선 차체 침범')
            # 제동 지연을 고려해 선 앞2m에서 목표 속도가0이 된다.
            cap=math.sqrt(2*1.8*max(0.,gap-2.))
            target=min(desired,cap)
        self.rows.append(dict(sim_s=now,vehicle=name,light=light,stage=self.stage,applies=applies,
            front_gap_m=gap,speed_m_s=state['speed'],input_target_m_s=desired,target_m_s=target,x=state['pose']['x']))
        return target,light,gap,applies

    def restore(self):
        for sid,(state,frozen) in self.original.items():
            self.lights[sid].set_state(state);self.lights[sid].freeze(frozen)

    def report(self):
        return dict(source='CARLA TrafficLight.get_state + 지도 정지선; 카메라 인식 아님',
            actor_ids={sid:a.id for sid,a in self.lights.items()},signal_binding=self.signal_binding,stop_x=self.stop_x,events=self.events,rows=self.rows)
