"""차체 간 거리 및 이전 성공 경로의 보수적 외곽 상자 대조. 서버 호출 없음."""
import csv
import json
import math
from pathlib import Path
import unittest
from truck_fixture import polygon_distance

ROOT=Path(__file__).resolve().parents[1]


def rectangle(x0,y0,x1,y1):
    return [(x0,y0),(x1,y0),(x1,y1),(x0,y1)]


class TruckTests(unittest.TestCase):
    def test_gap(self):
        self.assertAlmostEqual(polygon_distance(rectangle(0,0,2,2),rectangle(3,0,4,2)),1)

    def test_diagonal(self):
        self.assertAlmostEqual(polygon_distance(rectangle(0,0,1,1),rectangle(2,2,3,3)),math.sqrt(2))

    def test_cross_without_inside_corners(self):
        self.assertEqual(polygon_distance(rectangle(-3,-1,3,1),rectangle(-1,-3,1,3)),0)

    def test_touch_and_inside(self):
        self.assertEqual(polygon_distance(rectangle(0,0,2,2),rectangle(2,0,3,2)),0)
        self.assertEqual(polygon_distance(rectangle(0,0,5,5),rectangle(1,1,2,2)),0)

    def test_previous_route_conservative_boxes(self):
        layout=json.loads((ROOT/'results/truck-layout-20260928-031526-fr0ks60f/dimensions/summary.json').read_text())
        half=layout['length_m']/2
        truck=rectangle(50-half,-.4,50+half,layout['plan']['truck_right_n_m'])
        other=rectangle(90-2.43,-2-1.082,90+2.43,-2+1.082)
        minimum=[float('inf'),float('inf')]
        rows=0
        with (ROOT/'results/path-tracking-20260927-211017-osv4ve0_/trial-01/vehicle.csv').open() as f:
            for r in csv.DictReader(f):
                box=rectangle(float(r['rear_s_m']),float(r['lateral_min_m']),float(r['front_s_m']),float(r['lateral_max_m']))
                for i,p in enumerate((truck,other)):
                    gap=polygon_distance(box,p);minimum[i]=min(minimum[i],gap)
                    self.assertGreaterEqual(gap,.3)
                rows+=1
        self.assertGreater(rows,100)
        print(f'이전 {rows}표본의 축 정렬 외곽 상자 대조: 화물차 {minimum[0]:.4f}m, 대기B {minimum[1]:.4f}m. 새 실행 보장 아님.')


if __name__=='__main__':unittest.main()
