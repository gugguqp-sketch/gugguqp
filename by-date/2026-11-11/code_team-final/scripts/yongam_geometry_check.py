"""정상 A/B 기준 경로 차체 영역 비교. 시간 조합·추종 오차는 별도 검증 필요."""
import argparse
import json
import math
from pathlib import Path
from t_junction_fixture import polygon_distance
from yongam_routes import rectangle


def check(routes,box,out):
    out.mkdir(exist_ok=False)
    extent=box['extent'];offset=box['offset'];a=routes['A'];b=routes['B']
    results={}
    for margin in (0,.3):
        aa=[rectangle(p,extent,offset,margin) for p in a]
        bb=[rectangle(p,extent,offset,margin) for p in b]
        best=(1e9,0,0)
        radius=math.hypot(extent[0]+margin,extent[1]+margin)
        for i,p in enumerate(a):
            for j,q in enumerate(b):
                if math.hypot(p['x']-q['x'],p['y']-q['y'])>best[0]+2*radius+.1:continue
                d=polygon_distance(aa[i],bb[j])
                if d<best[0]:best=(d,i,j)
        d,i,j=best
        results[str(margin)]=dict(min_gap_m=d,A_index=i,B_index=j,A_pose=a[i],B_pose=b[j],
                                  A_polygon=aa[i],B_polygon=bb[j])
    report=dict(method='0.5m 경로 표본의 모든 A/B 자세 조합에 대한 회전 차체 사각형 최소 거리',
                dimensions=box,results=results,
                limits='동시 주행 위험 확률·실제 타이어/연석·추종 오차·가림 검증 아님. 다른 시각의 자세도 조합한 보수적 경로 영역 비교')
    (out/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    def xy(p):return 520+p[0]*7,360+p[1]*7
    svg=['<svg xmlns="http://www.w3.org/2000/svg" width="1000" height="760" viewBox="0 0 1000 760"><rect width="1000" height="760" fill="white"/>',
         '<text x="20" y="28" font-size="19">정상 경로와 차체 영역 비교 — 위쪽=북쪽, CARLA y는 아래로 증가</text>']
    colors={'A':'#1479d0','B':'#e37c19','C':'#777'}
    for name,points in routes.items():
        pts=' '.join(f'{xy((p["x"],p["y"]))[0]:.2f},{xy((p["x"],p["y"]))[1]:.2f}' for p in points)
        svg.append(f'<polyline points="{pts}" fill="none" stroke="{colors[name]}" stroke-width="3"/>')
        for p in points[::8]:
            poly=rectangle(p,extent,offset)
            pts=' '.join(f'{xy(v)[0]:.2f},{xy(v)[1]:.2f}' for v in poly)
            svg.append(f'<polygon points="{pts}" fill="{colors[name]}" fill-opacity=".1" stroke="{colors[name]}" stroke-width=".5"/>')
    for k,name in enumerate('ABC'):svg.append(f'<text x="20" y="{65+k*25}" fill="{colors[name]}" font-size="17">{name}</text>')
    svg.append(f'<text x="20" y="710" font-size="17">차체 표본 최소 여유 {results["0"]["min_gap_m"]:.3f}m / 양쪽 0.3m 확장 후 {results["0.3"]["min_gap_m"]:.3f}m</text></svg>')
    (out/'paths.svg').write_text(''.join(svg))
    print({k:v['min_gap_m'] for k,v in results.items()})


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--routes',type=Path,required=True);p.add_argument('--trial',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args();check(json.loads(args.routes.read_text()),json.loads(args.trial.read_text())['bbox'],args.output)
