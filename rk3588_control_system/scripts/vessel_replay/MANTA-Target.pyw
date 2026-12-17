"""Offline review of the deployed virtual vessel. No hardware or transport access."""
import tkinter as tk
import ctypes, math, time, sys, traceback, json
from pathlib import Path
from functools import lru_cache
from PIL import Image,ImageTk
HERE=Path(sys.argv[1]).expanduser().resolve() if len(sys.argv)>1 and not sys.argv[1].startswith('--') else Path.cwd()
TRACES={i:json.loads((HERE/f'trace-{i}.json').read_bytes()) for i in [2,3,12]}
BG='#071220';PANEL='#0e2032';GRID='#22384b';WHITE='#e6f3ff';LIGHT='#9db3c7';TEAL='#53ebc2';AMBER='#ffbb69'
COL=dict(tracking=TEAL,bearing_range='#f8db75',uwb_only=AMBER,predicting='#62a8fc',lost='#ff7779')
NAMES=dict(tracking='视觉测距',bearing_range='视觉方向 + UWB 距离',uwb_only='UWB 接替',predicting='短时预测',lost='全部丢失')
try:ctypes.windll.shcore.SetProcessDpiAwareness(2)
except Exception:pass
app=tk.Tk()
app.title('MANTA   /   虚拟目标船    ·    Jetson 三路录像复核')
sw,sh=app.winfo_screenwidth(),app.winfo_screenheight()
scale=min(sw*.94/1500,sh*.86/880)
app.geometry('%dx%d+%d+%d'%(1500*scale,880*scale,(sw-1500*scale)/2,sh*.035))
app.minsize(840,490)
cv=tk.Canvas(app,bg=BG,highlightthickness=0)
cv.pack(fill='both',expand=True)
def err(*args):
 with (HERE/'review-error.log').open('a',encoding='utf8') as f:traceback.print_exception(*args,file=f)
app.report_callback_exception=err
@lru_cache(maxsize=42)
def photo(n,path,w,h):
 p=HERE.parent/('vessel-test12-20261217' if n==12 else 'vessel-replay-20261217')/path
 if not p.is_file():return None
 with Image.open(p) as im:
    im.draft('RGB',(w,h))
    return ImageTk.PhotoImage(im.resize((w,h),Image.Resampling.BILINEAR))
class Player:
 def __init__(self):
    self.n=12;self.i=next(i for i,v in enumerate(TRACES[12]) if i>20 and v['mode']=='tracking' and v['speed']!=None and all(v['paths']))
    self.play=False;self.rate=1.;self.drag=False;self.buttons=[];self.last=None;self.s=1;self.before=time.monotonic();self.offset=0
    cv.bind('<Button-1>',self.click);cv.bind('<B1-Motion>',self.scrub);cv.bind('<ButtonRelease-1>',lambda e:setattr(self,'drag',False))
    app.bind('<space>',lambda e:self.toggle())
    app.bind('<Left>',lambda e:self.move(-1));app.bind('<Right>',lambda e:self.move(1));app.bind('n',lambda e:self.change())
    app.bind('<Escape>',lambda e:app.destroy())
    self.loop()
 def toggle(self):
    if self.i==len(TRACES[self.n])-1:self.i=0
    self.play=not self.play
 def select(self,n):
    self.n=n;self.i=0;self.offset=0
 def move(self,d):self.play=False;self.i=min(len(TRACES[self.n])-1,max(0,self.i+d))
 def change(self):
    a=TRACES[self.n];self.play=False
    self.i=next((j for j in range(self.i+1,len(a)) if a[j]['mode']!=a[self.i]['mode']),0)
 def loop(self):
    now=time.monotonic()
    if self.play:
        self.offset+=min(now-self.before,.3)*20*self.rate
        self.i+=int(self.offset);self.offset%=1
        if self.i>=len(TRACES[self.n]):self.i=len(TRACES[self.n])-1;self.play=False
    self.before=now
    key=self.n,self.i,self.play,self.rate,cv.winfo_width(),cv.winfo_height()
    if key!=self.last and key[-2]>400:
        self.s=min(key[-2]/1500,key[-1]/880);self.redraw();self.last=key
    app.after(17,self.loop)
 def click(self,e):
    x,y=e.x/self.s,e.y/self.s
    if 754<=y<=795:self.drag=True;self.scrub(e);return
    for l,t,r,b,action in self.buttons:
        if l<=x<=r and t<=y<=b:action();return
 def scrub(self,e):
    if self.drag:
        self.play=False;self.i=round(max(0,min(1,(e.x/self.s-26)/1446))*(len(TRACES[self.n])-1))
 def redraw(self):
    cv.delete('all');s=self.s;self.buttons=[]
    def label(x,y,text,size=17,c=WHITE,bold=False,anchor='w'):
        cv.create_text(x*s,y*s,anchor=anchor,text=text,font=('Microsoft YaHei UI',-max(9,round(size*s)),'bold' if bold else 'normal'),fill=c)
    def rect(x,y,w,h,c=PANEL,b=None):
        cv.create_rectangle(x*s,y*s,(x+w)*s,(y+h)*s,fill=c,outline=b or c,width=1)
    def line(x,y,u,v,c=GRID,w=1):
        cv.create_line(x*s,y*s,u*s,v*s,fill=c,width=max(1,w*s))
    def dot(x,y,r,c,fill=''):
        cv.create_oval((x-r)*s,(y-r)*s,(x+r)*s,(y+r)*s,outline=c,fill=fill,width=max(1.2,s*2))
    def btn(x,y,w,text,fn,active=False):
        rect(x,y,w,40,'#143b42' if active else '#152a3e',TEAL if active else GRID)
        label(x+w/2,y+20,text,17,TEAL if active else WHITE,True,'center');self.buttons.append((x,y,x+w,y+40,fn))
    a=TRACES[self.n];v=a[self.i];mode=v['mode'];col=COL[mode]
    label(26,37,'MANTA',30,TEAL,True);label(176,37,'虚拟目标船',26,WHITE,True)
    label(380,38,'录像回放    /    三路双目 + UWB    ·    20 Hz 定位复核',17,LIGHT)
    for j,n in enumerate(TRACES):btn(1046+146*j,17,134,'片段 %02d'%n,lambda n=n:self.select(n),self.n==n)
    for j,name in enumerate(['左舷','船首','右舷']):
        x=26+j*488;selected=v['cam']==j+1
        rect(x,77,472,307,PANEL,col if selected else GRID)
        label(x+15,97,'0%d     %s'%(j+1,name),18,col if selected else WHITE,True)
        label(x+457,97,'定位来源' if selected else '检出船体' if v['boxes'][j] else '—',15,col if selected else LIGHT,False,'e')
        path=v['paths'][j];pic=photo(self.n,path,round(470*s),round(265*s)) if path else None
        if pic:cv.create_image((x+1)*s,118*s,image=pic,anchor='nw')
        else:label(x+236,244,'无同期画面',17,LIGHT,False,'center')
        if pic and v['boxes'][j]:
            l,t,r,b=v['boxes'][j]
            for w,c in [(4,BG),(2,col if selected else '#aaddff')]:
                cv.create_rectangle((x+1+l*470/1280)*s,(118+t*265/720)*s,(x+1+r*470/1280)*s,(118+b*265/720)*s,outline=c,width=max(1,w*s))
    rect(26,402,740,330);rect(782,402,692,330)
    label(46,429,'相对轨迹',20,WHITE,True);label(742,429,'船首向上    ·    网格 1 m',15,LIGHT,False,'e')
    cx,cy,step=394,675,37
    def proj(x,y):return cx+x*step,cy-y*step
    for i in range(-8,9):line(cx+i*step,453,cx+i*step,704)
    for i in range(7):line(68,cy-i*step,724,cy-i*step)
    line(cx,453,cx,705,'#4a6174')
    label(69,681,'左',14,LIGHT);label(724,681,'右',14,LIGHT,False,'e')
    cv.create_polygon(*[q*s for q in (cx,cy-12,cx-8,cy+8,cx,cy+4,cx+8,cy+8)],fill=WHITE)
    for j in range(max(1,self.i-79),self.i+1):
        a0,a1=a[j-1],a[j]
        if all(k['x']!=None and -.7<k['y']<5.92 for k in [a0,a1]):
            line(*proj(a0['x'],a0['y']),*proj(a1['x'],a1['y']),'#24566a' if j<self.i-30 else '#4098a3',2)
    if v['radio']:dot(*proj(*v['radio']),9,AMBER)
    if v['rx']!=None:
        xx,yy=proj(v['rx'],v['ry']);line(xx-7,yy,xx+7,yy,WHITE,2);line(xx,yy-7,xx,yy+7,WHITE,2)
    if v['x']!=None:
        xx,yy=proj(v['x'],v['y']);dot(xx,yy,5,TEAL,TEAL);dot(xx,yy,13,TEAL)
    label(105,713,'●  虚拟目标显示点',14,TEAL);label(332,713,'○  UWB 实测',14,AMBER);label(539,713,'＋  跟随输入',14)
    label(805,433,('0%d   /   '%v['cam'] if v['cam'] else '')+NAMES[mode],24,col,True)
    label(1446,434,'实测距今   %s ms'%v['age'],17,LIGHT,False,'e');line(805,460,1450,460)
    def field(x,y,k,val,unit='m'):
        label(x,y,k,15,LIGHT);label(x,y+36,('%.2f  %s'%(val,unit) if val!=None else '—'),25,WHITE,True)
    field(808,486,'输入 X   /   右为正',v['rx']);field(1028,486,'输入 Y   /   前为正',v['ry']);field(1250,486,'相对速度',v['speed'],'m/s')
    field(808,578,'视觉距离',v['range']);field(1028,578,'信标距离',math.hypot(*v['radio']) if v['radio'] else None)
    field(1250,578,'相对运动方向',v['course'],'°')
    line(805,652,1450,652)
    label(807,678,'原始观测与显示轨迹分开。相对运动方向以船首为 0°，向右递增。',16,LIGHT)
    label(807,706,('第 12 段使用 Jetson 实测时延' if self.n==12 else '本段按 140 ms 处理延迟模拟')+'    ·    回放不连接推进系统',15,LIGHT)
    for j,k in enumerate(['tracking','bearing_range','uwb_only','predicting','lost']):
        label(27+[0,134,368,520,655][j],750,'●  '+NAMES[k],15,COL[k])
    label(1472,750,'%.2f  /  %.2f s'%(v['t']/1000,len(a)*.05),17,WHITE,True,'e')
    last=0
    for j in range(1,len(a)+1):
        if j==len(a) or a[j]['mode']!=a[last]['mode']:
            rect(26+1446*last/len(a),773,1446*(j-last)/len(a),10,COL[a[last]['mode']]);last=j
    cursor=26+1446*self.i/(len(a)-1);line(cursor,764,cursor,793,WHITE,3);dot(cursor,779,6,WHITE,WHITE)
    btn(26,812,112,'暂停' if self.play else '播放',self.toggle,True)
    btn(150,812,105,'上一帧',lambda:self.move(-1));btn(266,812,105,'下一帧',lambda:self.move(1))
    btn(382,812,163,'下次切换   N',self.change)
    for j,rate in enumerate([.5,1,2]):btn(578+j*85,812,74,'%g ×'%rate,lambda r=rate:setattr(self,'rate',r),self.rate==rate)
    label(1473,832,'空格播放    ·    方向键步进    ·    拖动色带定位',16,LIGHT,False,'e')
player=Player()
if '--test' in sys.argv:
 app.withdraw()
 def check():
    for n in TRACES:
        player.select(n)
        for i in [0,35,100,len(TRACES[n])-1]:
            player.i=i;player.redraw();app.update_idletasks()
    app.destroy()
 app.after(300,check)
app.mainloop()
