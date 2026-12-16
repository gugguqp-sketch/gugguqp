"""단독 시험의 CARLA 채점용 차체 기준점 궤적 비교."""
import json
from pathlib import Path

def draw(base,other,out):
    svg=['<svg xmlns="http://www.w3.org/2000/svg" width="1060" height="560" viewBox="0 0 1060 560">',
         '<rect width="100%" height="100%" fill="#0e1927"/><g font-family="sans-serif" fill="#e3f1ff">',
         '<text x="42" y="51" font-size="28" font-weight="bold">빈 공간이 달라지면 후진 경로도 달라질까?</text>',
         '<text x="42" y="85" font-size="17">CARLA 주차층 단독 시험  ·  차량 기준점의 실제 이동 경로  ·  점선은 전진, 실선은 후진</text>']
    def x(s):return (s-54)*41+100
    def y(t):return t*41+153
    for i in range(9):
        a=x(56.1+2.74*i)
        svg.append(f'<path d="M{a} 296v202" stroke="#40546a"/>')
        if i<8:svg.append(f'<text x="{a+45}" y="527" font-size="16">{i+1}번</text>')
    svg.append(f'<path d="M{x(56.1)} 498h{41*2.74*8}" stroke="#40546a"/>')
    for folder,label,color,at in ((base,'기본 배치','#58e6cb',198),(other,'앞쪽 틈을 좁힌 배치','#ffb55a',540)):
        rows=json.loads((folder/'steps.json').read_text())
        r=json.loads((folder/'report.json').read_text())
        assert r['verified']
        for rev in [False,True]:
            pts=' '.join(f'{x(z[6]):.2f},{y(z[7]):.2f}' for z in rows if z[-1]==rev)
            svg.append(f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="{4 if rev else 2}" stroke-dasharray="{"none" if rev else "7 6"}"/>')
        a,b=x(rows[-1][6]),y(rows[-1][7])
        svg.append(f'<circle cx="{a}" cy="{b}" r="7" fill="{color}"/><text x="{at}" y="123" fill="{color}" font-size="19">{label} · 회전 반경 {r["radius"]:.2f} m</text>')
    out.write_text('\n'.join(svg+['</g></svg>']))
if __name__=='__main__':
    import sys
    draw(*map(Path,sys.argv[1:]))
