import json, math, csv, sys
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle
sys.path.insert(0, str(Path(__file__).parent))
import recon
plt.rcParams['font.family'] = 'Noto Sans CJK JP'
OUT = Path(sys.argv[1]); OUT.mkdir(parents=True, exist_ok=True)
TEXT, TEXT2, GRID = '#191919', '#666666', '#d9d9d9'
BIKE, EGO, CRIT, TRUCK = '#257de0', '#f47230', '#ec4647', '#bdbdbd'
RUNS = [('C01 · 완료 (Space 80)', 'demo-cross-truck-parking-20261213-165049-55603'),
        ('C03 · 중단 (Space 88)', 'demo-cross-truck-parking-20261213-165438-56883'),
        ('C04 · 중단 (Space 90)', 'demo-cross-truck-parking-20261213-165508-57137'),
        ('C05 · 중단 (Space 92)', 'demo-cross-truck-parking-20261213-165538-57400'),
        ('10회차 · 중단 (Space 96)', 'demo-cross-truck-parking-20261213-164319-53935')]
data = []
for name, f in RUNS:
    d, tb, rows, hl = recon.run(f)
    rows = [r for r in rows if r['sim_s'] >= d['motorcycle_launch_s'] - .05 and r['sim_s'] <= 10]
    m = min(rows, key=lambda r: r['gap_bike_m'])
    at = lambda s: min(rows, key=lambda r: abs(r['sim_s'] - s))
    data.append(dict(name=name, d=d, tb=tb, rows=rows, hl=hl, m=m, obs=at(d['motorcycle_observed']['sim_s']), risk=at(d['motorcycle_risk']['sim_s'])))
    with open(OUT / f"path-{name.split(' ')[0]}.csv", 'w', newline='', encoding='utf-8-sig') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)

def scene(ax, x):
    ax.set_facecolor('white')
    for lx in (-3.3, 3.3): ax.axvline(lx, color=GRID, lw=1)
    ax.axvline(0, color='#9c9c9c', lw=1.2, ls=(0, (6, 4)))
    tb = x['tb']
    ax.axhline(tb['stop_line_y'], color='#9c9c9c', lw=1)
    hw = 1.443
    ax.add_patch(Rectangle((-1.645 - hw, tb['truck_tail_y']), 2 * hw, tb['truck_front_y'] - tb['truck_tail_y'], fc=TRUCK, ec='white', lw=2, zorder=2))
    rs = x['rows']
    ax.plot([r['bike_x'] for r in rs], [r['bike_y'] for r in rs], color=BIKE, lw=2, zorder=3)
    ax.plot([r['ego_x'] for r in rs], [r['ego_y'] for r in rs], color=EGO, lw=2, zorder=3)
    m = x['m']
    ax.add_patch(Polygon(recon.box(m['ego_x'], m['ego_y'], m['ego_yaw'], *recon.EGO), fc=EGO, alpha=.35, ec=EGO, lw=2, zorder=4))
    ax.add_patch(Polygon(recon.box(m['bike_x'], m['bike_y'], m['bike_yaw'], x['hl'], recon.MOTO_HW), fc=BIKE, alpha=.45, ec=BIKE, lw=2, zorder=4))
    return m

# 그림 1: 전체 경로
fig, axes = plt.subplots(1, 5, figsize=(15, 10.5), sharey=True)
for ax, x in zip(axes, data):
    m = scene(ax, x)
    for key, lab, dy in (('obs', '첫 추적', 0), ('risk', '위험 판단', 0)):
        r = x[key]
        ax.plot(r['bike_x'], r['bike_y'], 'o', ms=8, mfc='white', mec=BIKE, mew=2, zorder=5)
        ax.annotate(f"{lab} {r['sim_s']:.2f}s", (r['bike_x'], r['bike_y']), xytext=(-8, 0), textcoords='offset points', ha='right', va='center', fontsize=9, color=TEXT)
    yaw = math.radians(m['ego_yaw']); fx, fy = math.cos(yaw), math.sin(yaw); px, py = -fy, fx
    cx, cy = m['ego_x'] + recon.EGO[0] * fx, m['ego_y'] + recon.EGO[0] * fy
    corner = min([(cx + recon.EGO[1] * px, cy + recon.EGO[1] * py), (cx - recon.EGO[1] * px, cy - recon.EGO[1] * py)])
    ax.plot(*corner, marker='X', ms=11, color=CRIT, mec='white', mew=1.5, zorder=6)
    ax.annotate(f"최소 {x['d']['min_body_gap_m']:.2f} m\n{m['sim_s']:.2f}s", corner, xytext=(10, 18), textcoords='offset points', fontsize=9, color=TEXT, fontweight='bold')
    ax.text(-1.645, (x['tb']['truck_tail_y'] + x['tb']['truck_front_y']) / 2, '트럭', ha='center', va='center', fontsize=9, color=TEXT)
    ax.set_xlim(-5.5, 5.5); ax.set_ylim(12, -45); ax.set_aspect('equal')
    ax.set_title(x['name'], fontsize=11, color=TEXT, loc='left')
    ax.tick_params(colors=TEXT2, labelsize=8)
    for s in ax.spines.values(): s.set_color(GRID)
    ax.set_xlabel('x (m)', color=TEXT2, fontsize=9)
axes[0].set_ylabel('y (m) · 위쪽이 북쪽', color=TEXT2, fontsize=9)
axes[0].text(5.3, x['tb']['stop_line_y'] + .4, '북쪽 정지선', fontsize=8, color=TEXT2, ha='right', va='top')
axes[0].text(0.15, -44, '중앙선', fontsize=8, color=TEXT2)
from matplotlib.lines import Line2D
fig.legend(handles=[Line2D([], [], color=BIKE, lw=2, label='오토바이 경로 (남쪽으로 내려옴)'), Line2D([], [], color=EGO, lw=2, label='우리 차 경로 (북쪽으로 오다 좌회전)'),
                    Line2D([], [], marker='o', ls='', mfc='white', mec=BIKE, mew=2, ms=8, label='LiDAR 첫 추적 · 위험 판단 때 오토바이 위치'),
                    Line2D([], [], marker='X', ls='', color=CRIT, mec='white', ms=11, label='최소 간격 순간 우리 차 왼앞모서리 (상자 = 그 순간의 두 차체)')],
           loc='upper center', ncol=2, frameon=False, fontsize=9.5, bbox_to_anchor=(.5, .955))
fig.subplots_adjust(top=.87, bottom=.06, wspace=.08)
fig.suptitle('트럭 뒤 오토바이 경로와 근접 지점 · CARLA 실제 실행 5회', x=.01, ha='left', y=.99, fontsize=14, color=TEXT)
fig.text(.01, -.01, '오토바이 좌우 위치는 summary.json의 경로 변수로 다시 계산, 진행 위치·우리 차 위치는 프레임 기록(truck_motion.csv·telemetry.jsonl). 계산 간격은 기록 간격과 2.5 cm 안에서 일치.', fontsize=8.5, color=TEXT2)
fig.savefig(OUT / 'bike-path-overview.png', dpi=150, bbox_inches='tight', facecolor='white'); plt.close(fig)

# 그림 2: 근접 지점 확대
fig, axes = plt.subplots(1, 5, figsize=(16, 6.6), sharey=True)
for ax, x in zip(axes, data):
    m = scene(ax, x)
    yaw = math.radians(m['ego_yaw']); fx, fy = math.cos(yaw), math.sin(yaw); px, py = -fy, fx
    cx, cy = m['ego_x'] + recon.EGO[0] * fx, m['ego_y'] + recon.EGO[0] * fy
    corner = min([(cx + recon.EGO[1] * px, cy + recon.EGO[1] * py), (cx - recon.EGO[1] * px, cy - recon.EGO[1] * py)])
    edge = -1.65 + recon.MOTO_HW
    ax.axvline(edge, color=BIKE, lw=1, ls=(0, (2, 2)), zorder=1)
    ax.plot(*corner, marker='X', ms=11, color=CRIT, mec='white', mew=1.5, zorder=6)
    ax.text(.03, .03, f"최소 간격 {x['d']['min_body_gap_m']:.2f} m ({m['sim_s']:.2f}s)\n우리 차 왼앞모서리(빨간 X)가\n중앙선을 {-corner[0]:.2f} m 넘음\n오토바이 오른끝까지 {corner[0]-edge:+.2f} m", transform=ax.transAxes,
            fontsize=8.5, color=TEXT, va='bottom', ha='left', bbox=dict(fc='white', ec=GRID, pad=4), zorder=7)
    ax.set_xlim(-4.2, 3.6); ax.set_ylim(13.5, -3.5); ax.set_aspect('equal')
    ax.set_title(x['name'], fontsize=11, color=TEXT, loc='left')
    ax.tick_params(colors=TEXT2, labelsize=8)
    for s in ax.spines.values(): s.set_color(GRID)
    ax.set_xlabel('x (m)', color=TEXT2, fontsize=9)
axes[0].set_ylabel('y (m) · 위쪽이 북쪽', color=TEXT2, fontsize=9)
fig.legend(handles=[Polygon([[0, 0]], fc=BIKE, alpha=.45, ec=BIKE, label='오토바이 (자기 차로 중앙 x = −1.65)'), Polygon([[0, 0]], fc=EGO, alpha=.35, ec=EGO, label='우리 차 (정지 상태)'),
                    Line2D([], [], color=BIKE, lw=1, ls=(0, (2, 2)), label='오토바이 오른쪽 끝선'), Line2D([], [], color='#9c9c9c', lw=1.2, ls=(0, (6, 4)), label='중앙선')],
           loc='upper center', ncol=4, frameon=False, fontsize=9.5, bbox_to_anchor=(.5, .93))
fig.subplots_adjust(top=.84, bottom=.08, wspace=.06)
fig.suptitle('근접 지점 확대 · 최소 간격 순간 (우리 차는 이미 정지)', x=.01, ha='left', y=.99, fontsize=14, color=TEXT)
fig.savefig(OUT / 'bike-contact-zoom.png', dpi=150, bbox_inches='tight', facecolor='white'); plt.close(fig)
print('ok')
