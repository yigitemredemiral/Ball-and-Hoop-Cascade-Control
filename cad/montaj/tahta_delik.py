"""60 x 30 cm MDF tabanin delik plani (ustten bakis). Olculer BallHoopCAD.py'den: tahta = (arkadan 17.8 + y/10, soldan 15 + x/10) cm."""
import os
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle as R, Circle as C
plt.rcParams.update({'font.family': 'Segoe UI', 'font.size': 14})
f, a = plt.subplots(figsize=(16, 10.5))
a.set_xlim(-6, 63); a.set_ylim(-9.5, 36); a.set_aspect('equal'); a.axis('off')
a.set_title('MDF DELİK PLANI, üstten bakış (cm)', fontsize=22, fontweight='bold')
X = lambda y: 17.8 + y / 10
Y = lambda x: 15 + x / 10
def r(y0, y1, x0, x1, c, z=2): a.add_patch(R((X(y0), Y(x0)), (y1 - y0) / 10, (x1 - x0) / 10, fc=c, ec='#555', lw=1.3, zorder=z))
a.add_patch(R((0, 0), 60, 30, fc='#ead9bd', ec='#333', lw=2))
r(-118, 0, -95, 95, '#d5d9de'); r(0, 40, -95, 95, '#e6e9ec'); r(10, 39.2, -99, 99, '#fff7e0', 3)
r(40, 330, -12, 12, '#d5d9de'); r(330, 386, -56, 56, '#d5d9de')
a.plot([0, 60], [15, 15], color='#777', lw=1, ls='--', zorder=4)
a.text(X(-59), 15.7, 'KUTU', ha='center', fontsize=18, fontweight='bold', zorder=5)
a.text(X(358), 15, 'KAMERA', ha='center', va='center', fontsize=14, fontweight='bold', rotation=90, zorder=5, bbox=dict(fc='#d5d9de', ec='none', pad=1))
a.text(X(24.6), 15, 'HOOP', ha='center', va='center', rotation=90, fontsize=13, color='#8a6d1c', zorder=5, bbox=dict(fc='#fff7e0', ec='none', pad=1))
RED, BLUE = '#c62828', '#1f5fbf'
for x in (-85, 85): a.add_patch(C((X(30), Y(x)), .45, fc=RED, ec='white', lw=1.5, zorder=8))
for y in (50, 62, 208, 222): a.add_patch(C((X(y), 15), .38, fc=BLUE, ec='white', lw=1.2, zorder=8))
def dimx(v, yy, c, y_from):
    a.plot([v, v], [y_from, yy - .3], color=c, lw=1, ls=':', zorder=7)
    a.text(v, yy - .4, f'{v:.1f}', color=c, ha='center', va='top', fontsize=15, fontweight='bold')
for v, yy in ((X(50), -3.4), (X(62), -1.2), (X(208), -3.4), (X(222), -1.2)): dimx(v, yy, BLUE, 15)
dimx(X(30), -1.2, RED, 6.5)
a.text(30, -6.9, 'Alttaki sayılar: tahtanın ARKA kenarından uzaklık', ha='center', fontsize=15)
for x in (-85, 0, 85):
    c = BLUE if x == 0 else RED
    a.text(-.6, Y(x), f'{Y(x):.1f}', color=c, ha='right', va='center', fontsize=15, fontweight='bold')
    if x: a.plot([0, X(30)], [Y(x)] * 2, color=c, lw=1, ls=':', zorder=7)
a.text(-4.6, 15, 'yan kenardan uzaklık', rotation=90, ha='center', va='center', fontsize=14)
a.annotate('', (0, 26.8), (6, 26.8), arrowprops=dict(arrowstyle='<->', lw=1.8)); a.text(3, 27.3, '6', ha='center', fontsize=15)
a.text(1.6, 9, 'ARKA\n(fişler)', ha='left', va='center', fontsize=13)
a.add_patch(C((33, 27.4), .45, fc=RED, ec='white')); a.text(34, 27.4, '2 delik, 4,5 mm uç, M4 cıvata', va='center', fontsize=15)
a.add_patch(C((33, 24.8), .38, fc=BLUE, ec='white')); a.text(34, 24.8, '4 delik, 3,5 mm uç, M3 cıvata', va='center', fontsize=15)
a.text(30, 31.2, 'Tahta 60 x 30', ha='center', fontsize=15)
f.savefig(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'tahta_delik.png'), dpi=90, bbox_inches='tight', facecolor='white')
