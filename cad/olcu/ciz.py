import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle as R, Circle as C
plt.rcParams.update({'font.family':'Segoe UI','font.size':15})
BOX,HOOP,ARM,PCB,MAG,RED='#d5d9de','#f3d9a4','#b9d8c2','#3f6fb5','#444','#c62828'
def fig(w,h,xl,yl,title):
    f,a=plt.subplots(figsize=(w,h)); a.set_xlim(*xl); a.set_ylim(*yl); a.set_aspect('equal'); a.axis('off')
    a.set_title(title,fontsize=20,fontweight='bold',pad=12); return f,a
def r(a,x0,x1,y0,y1,c,z=2): a.add_patch(R((x0,y0),x1-x0,y1-y0,fc=c,ec='#333',lw=1.3,zorder=z))
def dim(a,p,q,code,at,ext=()):
    for e in ext: a.plot(*zip(*e),color=RED,lw=1,ls=':',zorder=8)
    a.annotate('',p,q,arrowprops=dict(arrowstyle='<->',color=RED,lw=2.4,shrinkA=0,shrinkB=0),zorder=9)
    a.text(*at,code,color='white',fontsize=17,fontweight='bold',ha='center',va='center',zorder=10,bbox=dict(boxstyle='round,pad=0.25',fc=RED,ec='none'))
def lab(a,t,xy,at,ha='center'):
    a.annotate(t,xy,at,ha=ha,va='center',fontsize=15,arrowprops=dict(arrowstyle='-',color='#555',lw=1.2),zorder=9)
def save(f,n): f.savefig(n,dpi=110,bbox_inches='tight',facecolor='white'); plt.close(f)

# 1: side view, arm removed
f,a=fig(9,10,(-52,82),(75,240),'1) YANDAN BAKIŞ (kol sökük)')
r(a,-45,0,80,157,BOX); r(a,2,10,119,137,'#c9b8e0')
r(a,10,13,80,227,HOOP); r(a,13,39.2,222,227,HOOP); r(a,13,30,121,135,HOOP); r(a,30,31.5,126,130,MAG,4)
a.text(-23,100,'KUTU',ha='center',fontsize=18,fontweight='bold')
lab(a,'hoop',(26,224.5),(26,236)); lab(a,'hub',(6,137),(-20,172)); lab(a,'çıkıntı',(24,135),(58,152)); lab(a,'mıknatıs',(31.5,128),(63,128))
dim(a,(0,108),(30,108),'A1',(18,101),[((30,121),(30,105))])
dim(a,(0,200),(39.2,200),'A2',(26,208),[((0,157),(0,203)),((39.2,222),(39.2,197))])
a.text(60,200,'hoop\'un\nön kenarına',ha='center',va='center',color=RED); a.text(54,108,'çıkıntının ucuna',ha='center',va='center',color=RED,fontsize=14)
save(f,'1_yandan.png')

# 2: front view
f,a=fig(9,10,(-112,125),(-8,240),'2) ÖNDEN BAKIŞ (kol sökük)')
a.add_patch(C((0,128),99,fc=HOOP,ec='#333',lw=1.3,zorder=2)); a.add_patch(C((0,128),88,fc='#fbf1da',ec='#333',lw=1,zorder=3))
r(a,-95,95,0,157,'none',5); a.plot([-95,95],[157,157],color='#333',lw=3,zorder=6)
a.add_patch(C((0,128),7,fc=HOOP,ec='#333',lw=1.5,zorder=6)); a.add_patch(C((0,128),2,fc=MAG,zorder=7))
a.text(0,12,'KUTU (hoop\'un arkasında)',ha='center',fontsize=15,fontweight='bold',zorder=7)
lab(a,'kutunun üst kenarı',(-60,157),(-55,176)); lab(a,'çıkıntı',(5,123),(45,100))
dim(a,(0,157),(0,135),'A3',(16,146)); dim(a,(-95,128),(-7,128),'A4',(-50,119))
dim(a,(108,157),(108,227),'A5',(108,192),[((95,157),(112,157)),((0,227),(112,227))])
save(f,'2_onden.png')

# 3: magnet to chip, arm mounted
f,a=fig(10,6.5,(6,72),(104,150),'3) KOL TAKILIYKEN, YANDAN YAKIN')
r(a,8,28,121,135,HOOP); r(a,28,29.5,126,130,MAG,4); r(a,40,42,116.5,139.5,PCB,4); r(a,37,40,126,130,'#111',5); r(a,42,60,110.5,145.5,ARM)
a.text(17,128,'çıkıntı',ha='center',va='center',zorder=5); a.text(52,128,'kol',ha='center',va='center',fontsize=18,fontweight='bold',zorder=5)
lab(a,'siyah çip',(38.5,130),(33,143)); lab(a,'kart',(41,117),(36,107)); lab(a,'mıknatıs',(28.8,126),(19,109))
dim(a,(28,132.5),(37,132.5),'D1',(32.5,137),[((37,130),(37,134))])
dim(a,(28,124),(29.5,124),'B1',(31.8,120.5))
save(f,'3_bosluk.png')

# 4: sensor board
f,(a,b)=plt.subplots(1,2,figsize=(12,7),gridspec_kw={'width_ratios':[1.5,1]})
for x in(a,b): x.set_aspect('equal'); x.axis('off')
a.set_xlim(-7,28); a.set_ylim(-8,27); b.set_xlim(-6,14); b.set_ylim(-8,27)
f.suptitle('4) AS5600 KARTI',fontsize=20,fontweight='bold')
a.set_title('çipli yüzü'); b.set_title('kenarından')
r(a,0,23,0,23,PCB); r(a,9,14,9.5,13.5,'#111',3); a.plot(11.5,11.5,'+',color='white',ms=12,mew=2,zorder=5)
dim(a,(0,-3),(23,-3),'C1',(11.5,-6)); dim(a,(0,11.5),(11.5,11.5),'C3',(4.5,14.5)); dim(a,(11.5,0),(11.5,11.5),'C3',(15,4.5))
r(b,2,3.6,0,23,PCB); r(b,3.6,5.1,9.5,13.5,'#111'); r(b,0,2,3,5,'#aaa'); r(b,0,2,17,19,'#aaa')
b.text(2.8,25,'kart',ha='center'); lab(b,'çip',(5.1,11.5),(9,15.5)); lab(b,'lehim',(1,17),(-3.5,12.5))
dim(b,(2,-1.5),(3.6,-1.5),'C2a',(2.8,-5)); dim(b,(3.6,8.5),(5.1,8.5),'C2b',(8.5,6.5)); dim(b,(0,20.5),(2,20.5),'C4',(-3,20.5))
save(f,'4_kart.png')

# 5: chip offset
f,a=fig(8,7.5,(-16,16),(-15,15),'5) ÇİP ORTADA MI? (önden, kol takılı)')
a.add_patch(C((0,0),7,fc=HOOP,ec='#333',lw=1.5)); a.plot(0,0,'+',color='#333',ms=22,mew=3,zorder=6)
r(a,.5,5.5,1,5,'#111',4); a.plot(3,3,'+',color='white',ms=16,mew=3,zorder=6)
lab(a,'çıkıntının ortası',(0,0),(-10,-10)); lab(a,'çipin ortası',(3,3),(10,11))
dim(a,(0,0),(3,0),'D2 sağ/sol',(8.5,-2.2),[((3,3),(3,0))]); dim(a,(0,0),(0,3),'D2 yukarı/aşağı',(-7,5),[((3,3),(0,3))])
save(f,'5_kaciklik.png')
