"""CARLA 없이: 모니터 표시 보강(속도 상한 표시, 1초 간격 예상 위치, 초입 요약, 표시 주기) 검사."""
import json
import tempfile
from pathlib import Path

from yongam_monitor_extras import annotate_tracks, prediction_series, entry_summary
from yongam_monitor_analysis import focus_metrics
from yongam_telemetry import Telemetry, snapshot
from test_yongam_flow_guard import left_turn_route, track, nearest


def main():
    route = left_turn_route()
    i0 = nearest(route, 1.65, 13.0)
    m = track('M', -1.2, 26.0, 0.0, -10.0, half=(0.4, 1.0))
    c = track('C', -1.65, -5.0, 0.0, 7.7)
    a = annotate_tracks([m, c], 10.0)
    assert a[0]['saturated'] and not a[1]['saturated'] and 'saturated' not in m, '원본 후보는 그대로, 사본에만 표시'
    f = focus_metrics(dict(x=1.65, y=13.0, yaw=-90.0, speed_m_s=2.0), [dict(t, lo=t['lo'] + [0.2], hi=t['hi'] + [1.5]) for t in a], ['M'])
    assert f['saturated'] and f['speed_cap'] == 10.0
    s = prediction_series(dict(x=1.65, y=13.0), m, route, i0, 1.2)
    assert [x['t'] for x in s] == [0.0, 1.0, 2.0, 3.0, 4.0]
    assert abs(s[1]['box'][0][1] - (m['lo'][1] - 10.0)) < 1e-9, '후보는 1초에 속도만큼 이동'
    assert s[0]['body'] != s[-1]['body'], 'A 예정 차체는 경로를 따라 이동'
    txt = entry_summary(route, nearest(route, 1.65, 21.5), dict(x=1.65, y=21.5, speed=3.0), annotate_tracks([c], 10.0))
    assert '맞은편 후보 C' in txt and '내 좌회전 통과' in txt, txt
    assert '접근 후보 없음' in entry_summary(route, nearest(route, 1.65, 21.5), dict(x=1.65, y=21.5, speed=3.0), [])
    # 표시 주기: 판단이 바뀌면 바로, 위험 중에는 0.1초
    with tempfile.TemporaryDirectory() as d:
        tel = Telemetry(Path(d), period=0.2, live_path=Path(d) / 'live.json')
        tel.configure(scenario=dict(flow_turn=True))
        row = dict(frame=1, sim_s=0.0, x=1.65, y=13.0, z=0.0, yaw=-90.0, speed_m_s=0.0)
        tel.publish(row, [], a, route, i0, [], decision=dict(kind='cruise', active=False))
        n0 = tel.count
        tel.publish(dict(row, frame=2), [], a, route, i0, [], decision=dict(kind='turn', active=True, mode='slow'))
        assert tel.count == n0 + 1, '판단이 바뀌면 주기와 상관없이 바로 표시'
        v = json.loads((Path(d) / 'live.json').read_text())
        assert v['metadata']['scenario']['flow_turn'] and v['tracks'][0]['saturated'] is True
        tel.close('완료')
    print('모니터 보강 검사 통과: 속도 상한 표시, 1초 간격 예상 위치, 초입 요약, 판단 변화 즉시 표시')


if __name__ == '__main__':
    main()
