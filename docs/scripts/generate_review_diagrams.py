from PIL import Image, ImageDraw, ImageFont
from pathlib import Path

OUT = Path(__file__).resolve().parents[1] / 'review_assets'
OUT.mkdir(parents=True, exist_ok=True)
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
FONT_BOLD = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
NAVY = '#16324F'; BLUE = '#1F6FEB'; TEAL = '#0F9D8A'; ORANGE = '#D97706'
TEXT = '#243447'; MUTED = '#5F6B7A'; LINE = '#C9D4E2'; BG = '#F4F7FB'; WHITE = '#FFFFFF'

def font(size, bold=False):
    return ImageFont.truetype(FONT_BOLD if bold else FONT, size)

def centered(draw, box, text, f, fill=TEXT, spacing=8):
    x0,y0,x1,y1=box
    bb=draw.multiline_textbbox((0,0),text,font=f,spacing=spacing,align='center')
    w,h=bb[2]-bb[0],bb[3]-bb[1]
    draw.multiline_text(((x0+x1-w)/2,(y0+y1-h)/2-bb[1]),text,font=f,fill=fill,spacing=spacing,align='center')

def box(draw, xy, title, body='', color=BLUE, fill=WHITE, title_size=34, body_size=27):
    x0,y0,x1,y1=xy
    draw.rounded_rectangle(xy, radius=22, fill=fill, outline=color, width=3)
    draw.rounded_rectangle((x0,y0,x1,y0+64),radius=22,fill=color)
    draw.rectangle((x0,y0+42,x1,y0+64),fill=color)
    centered(draw,(x0+12,y0,x1-12,y0+64),title,font(title_size,True),WHITE)
    if body:
        centered(draw,(x0+20,y0+75,x1-20,y1-12),body,font(body_size),TEXT,10)

def arrow(draw, start, end, color=MUTED, width=5):
    draw.line([start,end],fill=color,width=width)
    import math
    ang=math.atan2(end[1]-start[1],end[0]-start[0])
    size=16
    p1=(end[0]-size*math.cos(ang-0.55),end[1]-size*math.sin(ang-0.55))
    p2=(end[0]-size*math.cos(ang+0.55),end[1]-size*math.sin(ang+0.55))
    draw.polygon([end,p1,p2],fill=color)

def base(w,h,title,subtitle):
    im=Image.new('RGB',(w,h),BG); d=ImageDraw.Draw(im)
    d.text((60,35),title,font=font(44,True),fill=NAVY)
    d.text((60,96),subtitle,font=font(25),fill=MUTED)
    return im,d

# Overall architecture
im,d=base(1800,960,'售后标定总体技术架构','静态结果作为可回滚基准，动态结果通过独立验收后才能成为候选版本')
box(d,(70,170,1730,300),'统一数据底座','车端相机内参  ·  原始图像/点云/IMU  ·  PTP/gPTP 时基  ·  点级时间  ·  坐标与版本管理',NAVY,WHITE,34,28)
box(d,(70,390,540,650),'静态基准','Multi_LiCa\nFAST-Calib2\n\n建立可信外参\n支持工位复标与回滚',BLUE)
box(d,(665,390,1135,650),'动态离线标定','iKalibr（主）\nMINS（对照）\n\n动态 bag 批量求解\n估计外参与时间偏移',TEAL)
box(d,(1260,390,1730,650),'在线精化与监测','small_gicp / JMU\nMINS（监测）\n\n小误差精化\n漂移告警与收敛冻结',ORANGE)
for x in [305,900,1495]: arrow(d,(x,300),(x,390))
box(d,(260,735,1540,850),'独立验收与可观测性门禁','留出数据残差  ·  跨路线重复性  ·  Hessian/协方差  ·  时间偏移稳定性  ·  失败诊断',NAVY,'#EAF0F7',32,26)
for x in [305,900,1495]: arrow(d,(x,650),(x,735))
centered(d,(360,875,1440,935),'静态基准可回滚  ｜  动态候选审批  ｜  禁止未验收结果自动写车',font(29,True),NAVY)
im.save(OUT/'overall_architecture.png',quality=95)

# Calibration topology
im,d=base(1800,1020,'全车标定拓扑（逻辑示意）','Fairy 作为多雷达参考节点；每台相机与有效重叠最大的一台 Mid360 直接标定')
box(d,(680,395,1120,580),'Fairy（F）','360° × 32°\n多雷达参考节点',NAVY,WHITE,38,30)
positions=[(120,185,520,350),(1280,185,1680,350),(120,650,520,815),(1280,650,1680,815)]
labels=['Mid360_0','Mid360_1','Mid360_2','Mid360_3']
for pos,lab in zip(positions,labels):
    box(d,pos,lab,'静态累计 / 动态去畸变',BLUE,WHITE,34,25)
arrow(d,(520,300),(680,420)); arrow(d,(1280,300),(1120,420)); arrow(d,(520,730),(680,550)); arrow(d,(1280,730),(1120,550))
box(d,(560,760,1240,960),'8×森云相机（C0…C7）','7×100° + 1×60°\n每台相机选择最优重叠 Mid360\nCamera→Mid360→Fairy→Vehicle',TEAL,WHITE,36,28)
arrow(d,(900,760),(900,580),TEAL)
d.text((65,910),'注：相机与 Mid360 的具体配对由实际安装位置、FoV 和有效点云覆盖确定，本图不指定固定配对。',font=font(24),fill=MUTED)
im.save(OUT/'calibration_topology.png',quality=95)

# Roadmap
im,d=base(1800,720,'分阶段 PoC 与评审门禁','每一阶段以可交付物和量化验收结果进入下一阶段')
phases=[
 ('P0','数据契约','内参/时基/坐标\n消息与单位检查',NAVY),
 ('P1','最小静态闭环','单 Mid360 + 两类相机\nFairy + 单 Mid360',BLUE),
 ('P2','全车静态图','4 Mid360 + Fairy\n8 相机配对与外参组合',TEAL),
 ('P3','动态算法对比','iKalibr / MINS / JMU\nsmall_gicp 滑窗',ORANGE),
 ('P4','售后试点','多车重复性\n写车审批与回滚',NAVY),
]
xs=[45,400,755,1110,1465]
for i,((p,t,b,c),x) in enumerate(zip(phases,xs)):
    box(d,(x,205,x+290,565),p+'  '+t,b,c,WHITE,30,25)
    if i<4: arrow(d,(x+290,385),(xs[i+1],385),MUTED,4)
centered(d,(160,600,1640,675),'统一评审指标：精度  ·  重复性  ·  收敛率  ·  独立数据收益  ·  人工干预  ·  适配工作量',font(28,True),NAVY)
im.save(OUT/'poc_roadmap.png',quality=95)
print('generated', *sorted(str(p) for p in OUT.glob('*.png')), sep='\n')
