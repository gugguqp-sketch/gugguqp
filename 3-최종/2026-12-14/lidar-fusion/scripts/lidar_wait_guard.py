"""센서 관측으로 진입 대기를 요청하는 초기 보조 판단. 통행 순서 결정기는 아님."""


def evaluate(tracks, sensor_age_s):
    # 상대가 안 보인다는 이유만으로 통과 허가를 내리지 않는다.
    if sensor_age_s > .5:
        return dict(state='WAIT', reason='센서 정보 지연', brake=1., permit_entry=False)
    relevant=[t for t in tracks if t['confirmed'] and 3<t['xy'][0]<45 and abs(t['xy'][1])<6]
    if relevant:
        return dict(state='WAIT', reason='전방 충돌 가능 구역의 물체 후보', brake=1.,
                    permit_entry=False, track_ids=[t['id'] for t in relevant])
    return dict(state='UNVERIFIED',reason='통과 안전성 미확인',brake=1.,permit_entry=False)
