"""정지 후 명시적 메시지로 양보 제안. 상대 내부 수동 모드는 입력하지 않는다."""
from dataclasses import dataclass

@dataclass(frozen=True)
class Offer:
    sender: str
    timestamp: float
    can_wait: bool
    peer_pass_gap_m: float
    approach_speed_m_s: float
    stop_distance_m: float
    turn: str


def propose(own,peer,now):
    for msg in (own,peer):
        if not 0<=now-msg.timestamp<=.5:raise ValueError('협의 메시지 시간 초과')
    if own.sender==peer.sender:raise ValueError('송신 차량 식별자 중복')
    if own.can_wait and not peer.can_wait:return peer.sender
    if peer.can_wait and not own.can_wait:return own.sender
    if not own.can_wait and not peer.can_wait:return None
    # 양쪽 대기가 가능하면 이 동시 정지·좌회전/우회전 시험의 우회전 우선 기준 적용.
    if own.turn=='right' and peer.turn=='left':return own.sender
    if peer.turn=='right' and own.turn=='left':return peer.sender
    return None
