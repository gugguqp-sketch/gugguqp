"""전방 LiDAR 처리 작업 프로세스. front_lidar_fast.FastFrontSnow가 띄운다(직접 실행하지 않음).

표준 입력으로 패킷(HEADER + XYZI)을 받아 FrontCore로 처리하고, 표준 출력으로 결과(RESULT + 통계 JSON + XYZ)를 보낸다.
표준 입력이 닫히면(주 프로세스 종료) 끝난다.
"""
import json
import sys

from front_lidar_fast import HEADER, RESULT, FrontCore, read_exact


def main():
    cfg = json.loads(sys.argv[1])
    core = FrontCore(**cfg)
    source, sink = sys.stdin.buffer, sys.stdout.buffer
    sys.stdout = sys.stderr   # 다른 출력이 결과 통로에 섞이지 않게
    while True:
        head = read_exact(source, HEADER.size)
        if not head:
            break
        frame, size, *matrix = HEADER.unpack(head)
        raw = read_exact(source, size)
        if len(raw) != size:
            break
        points = core.process(frame, matrix, raw)
        stats = json.dumps(core.stats).encode()
        sink.write(RESULT.pack(frame, len(points), len(stats)))
        sink.write(stats)
        sink.write(points.astype('<f4').tobytes())
        sink.flush()


if __name__ == '__main__':
    main()
