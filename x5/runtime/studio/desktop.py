"""Native X5 workstation. One worker owns the MuJoCo model and GL context."""
import sys, time, queue, math, csv, secrets

from challenges import TITLES
TASK='fill_egg_holder'
LIMIT=180
ROUNDS=20
TRIO=("PD",)*3+("FF",)*3+("CTC",)*3
GAP_MS=1800
SCHEDULE={"FIVE":("A","PD","FF","CTC","NDO"),"FOUR":("A","PD","FF","CTC"),"TRIO":TRIO,"PILOT":("PD","FF","CTC")}

METHOD_NAMES={'A':'Skydive 基线','PD':'PD','FF':'PD + FF','CTC':'CTC','NDO':'CTC + NDO'}
class RoundEnd(Exception): pass
from pathlib import Path
from PySide6.QtCore import Qt, QThread, Signal, QTimer, QRect
from PySide6.QtGui import QImage, QPainter, QColor, QFont
from PySide6.QtWidgets import (QApplication,QMainWindow,QWidget,QLabel,QPushButton,
    QDoubleSpinBox,QVBoxLayout,QHBoxLayout,QGridLayout,QStackedWidget,QMessageBox,QFrame,QSizePolicy)
from recording import Recorder
from telemetry import Trace
from console_x5 import Session,mj,np,ROOT

NAMES={'top':'TOP    俯视','front':'FRONT    正视','side':'SIDE    侧视'}
class Station(Session):
    def __init__(self,mode):
        self.moving=False
        self.batch=time.strftime('%Y%m%d_%H%M%S_')+mode+'_'+secrets.token_hex(4)
        self.number=0
        self.sequence=SCHEDULE.get(mode)
        super().__init__(self.sequence[0] if self.sequence else mode,960,TASK)

    def new(self):
        if self.sequence and self.b.mode!=self.sequence[self.number]:
            from control import Bench,MOTION_SPEED
            self.r.close()
            self.b=Bench(self.sequence[self.number],TASK)
            self.b.motion_speed=MOTION_SPEED
            self.r=mj.Renderer(self.b.m,960,1440,max_geom=2000)
        self.number+=1
        super().new()
        self.trace=Trace(self.b,self.path)

    def log(self,cmd,**metadata):
        super().log(cmd,batch=self.batch,trial=self.number,**metadata)

    def views(self):
        result={}
        for cam in NAMES:
            self.r.update_scene(self.b.d,camera=cam)
            # MuJoCo 3.3.7, reuse a single FBO; no PNG or web round trip.
            w=720 if self.moving else 1440
            h=w*2//3
            buf=np.empty((h,w,3),dtype=np.uint8)
            ctx=self.r._mjr_context
            viewport=mj.MjrRect(0,0,w,h)
            mj.mjr_render(viewport,self.r.scene,ctx)
            mj.mjr_readPixels(buf,None,viewport,ctx)
            rgb=np.ascontiguousarray(buf[::-1])
            result[cam]=QImage(rgb.data,w,h,w*3,QImage.Format_RGB888).copy()
        return result

class Physics(QThread):
    frame=Signal(object,object,bool)
    error=Signal(str)
    def __init__(self,mode):
        super().__init__()
        self.mode=mode
        self.q=queue.Queue()
    def run(self):
        try:
            s=Station(self.mode)
            b=s.b
            start=None
            def publish(**extra):
                self.frame.emit(s.views(),dict(b.state(),logpath=str(s.path),batch=s.batch,trial=s.number,**extra),True)
            def guard():
                if b.t.score==100: raise RoundEnd('success')
                if start is not None and time.monotonic()>=start+LIMIT:
                    raise RoundEnd('timeout')
            def finish(reason):
                duration=0 if start is None else min(LIMIT,time.monotonic()-start)
                s.done=True
                result=dict(done=True,reason=reason,wall_seconds=round(duration,3),limit_s=LIMIT)
                result.update(s.trace.finish(reason,b.t.score,duration))
                s.log(['finish'],**result)
                publish(score=b.t.score,peak=b.peak,**result)
            b.step_guard=guard
            publish()
            while True:
                remaining=None if start is None or s.done else max(0,start+LIMIT-time.monotonic())
                try:item=self.q.get(timeout=remaining)
                except queue.Empty:
                    finish('timeout')
                    continue
                if item is None: break
                name,arm,value,stamp=item
                if name=='reset':
                    start=None
                    s.new()
                    b=s.b
                    b.step_guard=guard
                    publish()
                    continue
                if s.done: continue
                def moving(_):
                    if self.isInterruptionRequested(): raise InterruptedError
                    if b.elapsed-self.prev>=60:
                        self.prev=b.elapsed
                        s.moving=True
                        try:self.frame.emit(s.views(),b.state(),False)
                        finally:s.moving=False
                self.prev=b.elapsed
                try:
                    guard()
                    if name=='finish':
                        finish('manual')
                        continue
                    if start is None:
                        start=stamp
                        s.log(['timer_start'],limit_s=LIMIT)
                    s.trace.submit(arm,name,value,stamp)
                    if name in ('top','side'):
                        value=s.pick(arm,name,value)
                        name='target'
                    initial=b.elapsed
                    b.t.frame=moving
                    try:
                        b.act(arm,name,value)
                    except RoundEnd:
                        s.trace.end('partial')
                        if b.elapsed>initial:
                            b.actions+=1
                            s.log([arm,name,value],partial=True)
                        raise
                    finally:b.t.frame=None
                    s.trace.end('completed')
                    s.log([arm,name,value])
                    guard()
                    publish()
                except RoundEnd as end: finish(str(end))
                except InterruptedError: break
                except (ValueError,ZeroDivisionError) as e:
                    s.trace.end('rejected',str(e))
                    self.error.emit('目标不可达，请缩短距离' if 'math domain' in str(e) else str(e))
        except Exception as e:
            import traceback
            traceback.print_exc()
            self.error.emit('启动或渲染失败 · '+str(e))
        finally:
            if 's' in locals():
                if not s.done and not s.trace.raw.closed:
                    duration=0 if start is None else time.monotonic()-start
                    fields=s.trace.finish('interrupted',s.b.t.score,duration)
                    s.log(['interrupted'],reason='interrupted',wall_seconds=duration,**fields)
                s.r.close()

def label(text,kind=''):
    l=QLabel(text);l.setObjectName(kind)
    return l
def button(text,fn,kind=''):
    btn=QPushButton(text);btn.setObjectName(kind)
    btn.clicked.connect(lambda checked=False:fn())
    btn.setCursor(Qt.PointingHandCursor)
    return btn
def row(*items):
    r=QHBoxLayout();r.setSpacing(7)
    for item in items:
        if item is None:r.addStretch()
        else:r.addWidget(item)
    return r

class Camera(QWidget):
    clicked=Signal(str,object)
    def __init__(self):
        super().__init__()
        self.setSizePolicy(QSizePolicy.Expanding,QSizePolicy.Expanding)
        self.image=None
        self.box=QRect()
        self.name='top'
    def paintEvent(self,event):
        painter=QPainter(self)
        painter.fillRect(self.rect(),QColor('#121b23'))
        if self.image:
            size=self.image.size().scaled(min(c.width() for c in self.peers),min(c.height() for c in self.peers),Qt.KeepAspectRatio)
            self.box=QRect(0,0,size.width(),size.height())
            self.box.moveCenter(self.rect().center())
            painter.setRenderHint(QPainter.SmoothPixmapTransform)
            painter.drawImage(self.box,self.image)
        painter.end()
    def resizeEvent(self,event):
        for other in self.peers: other.update()
    def mousePressEvent(self,event):
        p=event.position()
        if event.button()==Qt.LeftButton and self.box.contains(p.toPoint()):
            self.clicked.emit(self.name,((p.x()-self.box.x())/self.box.width(),(p.y()-self.box.y())/self.box.height()))

STYLE="""
QWidget{background:#10161d;color:#edf1f6;font-size:14px}
QLabel{background:transparent}
QLabel#brand{font-size:20px;font-weight:700}
QLabel#sub{color:#a1b3c2;font-size:13px}
QLabel#read{font:14px Menlo;color:#dcf4f4}
QLabel#status{color:#72e0cf;font-weight:600}
QFrame#panel{background:#19242f;border:1px solid #2d3b49;border-radius:12px}
QPushButton,QDoubleSpinBox{border:1px solid #394a5b;border-radius:7px;background:#243343;padding:8px 7px;font-size:14px;font-weight:500}
QPushButton:hover{background:#30465c}
QPushButton:pressed{background:#1f5563}
QPushButton:checked,QPushButton#go{background:#84ead7;color:#0b312f;border:1px solid #84ead7;font-weight:650}
QPushButton#go:hover{background:#a1f6e8}
QPushButton#finish{color:#ffce9b;border-color:#845d40;background:#382d26}
QPushButton:disabled{color:#76909e;background:#1c2834;border-color:#293b4a}
QDoubleSpinBox{font-family:Menlo;background:#111c26}
"""
class Window(QMainWindow):
    def __init__(self,mode):
        super().__init__()
        self.mode=mode
        if mode not in ('A','PD','FF','CTC','NDO',*SCHEDULE): raise ValueError(mode)
        self.total=len(SCHEDULE[mode]) if mode in SCHEDULE else ROUNDS
        self.current=SCHEDULE.get(mode,(mode,))[0]
        self.scores=[]
        self.closing=False
        self.setWindowTitle('X5 Studio   /   '+TITLES[TASK]+'   ·   '+mode)
        self.order=tuple(NAMES)
        self.arm=0;self.step=10;self.busy=True;self.state=None;self.done=False
        self.img={}
        self.central=QWidget();self.setCentralWidget(self.central)
        lay=QVBoxLayout(self.central);lay.setContentsMargins(18,10,18,14);lay.setSpacing(10)
        self.counter=label('0 次动作     0.00 s','read')
        self.clock=label('','read')
        self.started=None
        self.timer=QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.tick()
        self.badge=label('准备录制')
        self.badge.setStyleSheet('color:#ff9387;font-weight:600')
        self.recorder=Recorder(self,self.badge)
        self.progress=label(f'第 01 / {self.total} 轮','status')
        self.reset=button('重新开始',self.restart)
        self.finish=button('结束并评分',lambda:self.send('finish'),'finish')
        self.method=label('    /    装蛋实验     ·     '+('A   方向控制' if mode=='A' else 'B   三视图   '+mode),'sub')
        lay.addLayout(row(label('X5 Studio','brand'),self.method,None,self.progress,label('  '),self.clock,label('  '),self.badge,label('  '),self.counter,label('   '),self.reset,self.finish))
        if self.total>1:
            self.reset.hide()
            self.finish.hide()
        views=QGridLayout();views.setSpacing(10)
        self.cams=[]
        for i,key in enumerate(self.order):
            name=label(NAMES[key],'sub')
            views.addWidget(name,0,i)
            cam=Camera();cam.peers=self.cams;cam.clicked.connect(self.click)
            views.addWidget(cam,1,i)
            views.setColumnStretch(i,1)
            self.cams.append(cam)
        lay.addLayout(views,1)
        self.panel=QWidget()
        panels=QHBoxLayout(self.panel);panels.setSpacing(10);panels.setContentsMargins(0,0,0,0)
        lay.addWidget(self.panel)
        def group(title,stack=None):
            box=QFrame();box.setObjectName('panel')
            if stack is None:panels.addWidget(box,1)
            else:stack.addWidget(box)
            col=QVBoxLayout(box);col.setContentsMargins(15,12,15,14);col.setSpacing(9)
            col.addWidget(label(title,'sub'))
            return col
        def action(text,name):return button(text,lambda:self.send(name))
        arm=group('机械臂    /    ARM')
        self.arms=[button(n,lambda j=j:self.choose(j)) for j,n in enumerate(['左臂   L','右臂   R'])]
        for btn in self.arms:btn.setCheckable(True)
        arm.addLayout(row(*self.arms))
        arm.addLayout(row(action('就位 Ready','ready'),action('复位 Home','home')))
        arm.addStretch()
        arm.addWidget(label('夹爪中心    /    TCP   mm','sub'))
        self.read=label('—','read');arm.addWidget(self.read)
        self.controls=QStackedWidget()
        panels.addWidget(self.controls,1)
        if self.current=='A':
            bar=group('步长    /    mm',self.controls)
            steps=QGridLayout();self.steps={}
            for j,n in enumerate([1,2,5,10,20,50]):
                b=button(str(n),lambda v=n:self.select(v))
                b.setCheckable(True);self.steps[n]=b;steps.addWidget(b,0,j)
            bar.addLayout(steps);self.select(10)
            bar.addSpacing(4);bar.addWidget(label('末端移动   /   JOG','sub'))
            jog=QGridLayout()
            for i,(text,name) in enumerate([('左  −X','left'),('右  +X','right'),('前  +Y','forward'),('后  −Y','back'),('上  +Z','up'),('下  −Z','down')]):
                jog.addWidget(action(text,name),i%2,i//2)
            bar.addLayout(jog)
        if mode!='A':
            bar=group('目标坐标    /    mm',self.controls)
            self.inputs=[]
            coords=QGridLayout()
            for axis in 'XYZ':
                field=QDoubleSpinBox();field.setRange(-1000,1000);field.setDecimals(1)
                field.setMinimumWidth(86);self.inputs.append(field)
                coords.addWidget(label(axis,'read'),0,len(self.inputs)-1)
                coords.addWidget(field,1,len(self.inputs)-1)
            bar.addLayout(coords)
            bar.addWidget(button('执行 XYZ',lambda:self.send('target',[v.value() for v in self.inputs]),'go'))
            bar.addWidget(label('点 TOP 设置 XY，点 SIDE 设置 Z。点击即执行。','sub'))
        grip=group('夹爪    /    GRIP')
        grip.addLayout(row(action('张开 Open','open'),action('闭合 Close','close')))
        grip.addWidget(action('等待 Wait','wait'))
        grip.addStretch()
        grip.addWidget(label('指间距    /    mm','sub'))
        self.gap=label('—','read');grip.addWidget(self.gap)
        self.status=label('正在初始化 MuJoCo…','status');self.status.setMinimumWidth(440)
        lay.addLayout(row(self.status,None,label('MuJoCo   /   ARX X5 × 2','sub')))
        self.choose(0);self.lock(True);self.update_views()
        rect=QApplication.primaryScreen().availableGeometry()
        width=min(1750,rect.width()-32)
        self.resize(width,min(round(width*2/9)+336,rect.height()-44))
        self.worker=Physics(mode);self.worker.frame.connect(self.receive);self.worker.error.connect(self.fail)
        self.worker.start()

    def select(self,n):
        self.step=n
        for k,b in self.steps.items():b.setChecked(n==k)
    def choose(self,j):
        self.arm=j
        for i,b in enumerate(self.arms):b.setChecked(i==j)
        self.telemetry()
    def telemetry(self):
        if not self.state:return
        j=self.arm;p=self.state['tcp'][j]
        self.read.setText('    '.join(f'{a} {x:.1f}' for a,x in zip('XYZ',p)))
        self.gap.setText(f"{self.state['gap'][j]:.1f}")
        self.counter.setText(f"{self.state['actions']} 次动作    {self.state['seconds']:.2f} s")
        if self.current!='A' and not self.busy:
            for field,v in zip(self.inputs,self.state['goal'][j] or p):field.setValue(v)
    def lock(self,v):
        self.busy=v
        self.panel.setEnabled(not v and not self.done)
        self.reset.setEnabled(not v);self.finish.setEnabled(not v and not self.done)
    def update_views(self):
        for cam,key in zip(self.cams,self.order):
            cam.image=self.img.get(key);cam.name=key;cam.update()
            cam.setCursor(Qt.CrossCursor if self.current!='A' and key!='front' else Qt.ArrowCursor)
    def click(self,c,uv):
        if self.current!='A' and c!='front' and not self.done:self.send(c,uv)
    def tick(self,elapsed=None):
        if elapsed is None:
            elapsed=0 if self.started is None else time.monotonic()-self.started
        left=max(0,math.ceil(LIMIT-elapsed))
        self.clock.setText(f'剩余 {left//60:02}:{left%60:02}')
        if not left and not self.done:self.lock(True)
    def send(self,name,value=None):
        if self.busy or (self.done and name!='reset'):return
        now=time.monotonic()
        if name=='reset':
            self.timer.stop()
            self.started=None
            self.tick()
        elif name!='finish' and self.started is None:
            self.started=now
            self.timer.start(100)
        self.lock(True)
        self.status.setText('执行中…')
        self.worker.q.put((name,self.arm,self.step if value is None else value,now))
    def restart(self):
        if self.done or QMessageBox.question(self,'重新开始','保留当前日志并开始新一轮？')==QMessageBox.Yes:
            self.recorder.stop()
            self.done=False;self.choose(0);self.send('reset')
    def advance(self):
        if self.closing or not self.done or len(self.scores)>=self.total:return
        self.done=False
        self.choose(0)
        if self.current=='A':self.select(10)
        self.send('reset')

    def save_trial(self,state):
        log=Path(state['logpath'])
        path=log.with_name(state['batch']+'_summary.csv')
        row={key:state[key] for key in ('trial','mode','score','peak','reason','actions','seconds','wall_seconds','decisions_submitted','decisions_accepted','decisions_rejected','partial_actions','path_submissions','trajectory_updates','online_edits','execution_wall_s','execution_sim_s','samples')}
        row.update(task=state['task'],method=METHOD_NAMES[state['mode']],success=int(state['score']==100),log=log.name,video=log.with_suffix('.mp4').name,
                   video_ok=int(not self.recorder.error))
        with path.open('a',newline='') as f:
            out=csv.DictWriter(f,fieldnames=list(row))
            if f.tell()==0:out.writeheader()
            out.writerow(row)

    def receive(self,images,state,final):
        if self.closing:return
        self.current=state['mode']
        if self.mode in ('FOUR','FIVE'):
            self.controls.setCurrentIndex(int(self.current!='A'))
            desc='A 方向控制' if self.current=='A' else '三视图 '+self.current
            self.method.setText('    /    '+TITLES[TASK]+' · 五组对比    '+METHOD_NAMES[self.current] if self.mode=='FIVE' else '    /    四组对比    '+desc)
        self.img=images;self.state=state;self.update_views()
        if final:
            self.done=state.get('done',self.done)
            if self.total>1:
                self.progress.setText(f"第 {state['trial']:02} / {self.total} 轮")
            if self.mode=='PILOT':
                self.method.setText(f"    /    单轮对比    {state['mode']}")
            if self.mode=='TRIO':
                self.method.setText(f"    /    三视图    {state['mode']}    {(state['trial']-1)%3+1}/3")
            self.lock(False)
            if self.done:
                self.timer.stop()
                self.tick(state['wall_seconds'])
                reason={'success':'成功','timeout':'时间到','manual':'手动结束'}[state['reason']]
                if 'score' in state:self.result=f"{reason}    最终 {state['score']} 分    峰值 {state['peak']} 分    ·    日志已保存到 runs"
                if self.total>1:
                    self.scores.append(state['score'])
                    success=self.scores.count(100)
                    avg=sum(self.scores)/len(self.scores)
                    end='实验完成' if len(self.scores)==self.total else '即将自动换轮'
                    self.result=f"{reason}  ·  本轮 {state['score']} 分  ·  成功 {success}/{len(self.scores)}  ·  均分 {avg:.1f}  ·  {end}"
                if self.mode=='TRIO' and len(self.scores)==self.total:
                    parts=[]
                    for i in range(0,self.total,3):
                        group=self.scores[i:i+3]
                        parts.append(f"{TRIO[i]}  {group}  均分 {sum(group)/3:.1f}  成功 {group.count(100)}/3")
                    self.result="实验完成   ·   "+"    |    ".join(parts)
                if self.mode in ('PILOT','FOUR','FIVE') and len(self.scores)==self.total:
                    self.result='实验完成    '+ '    |    '.join(f'{METHOD_NAMES[m]}  {x} 分' for m,x in zip(SCHEDULE[self.mode],self.scores))
                self.status.setText(self.result)
            else:self.status.setText('已就绪   ·   观察时仿真暂停' if any(state['goal']) else '请先选择机械臂并点击就位')
        self.telemetry()
        if final and self.done:
            self.central.layout().activate()
            self.recorder.stop(scored=True)
            if self.total>1:
                self.save_trial(state)
                if len(self.scores)<self.total:
                    QTimer.singleShot(GAP_MS,self.advance)
        elif final and self.recorder.path!=Path(state['logpath']).with_suffix('.mp4'):
            self.recorder.start(state['logpath'])
    def fail(self,msg):
        self.lock(False);self.status.setText(msg)
    def closeEvent(self,e):
        self.closing=True
        self.recorder.stop()
        self.worker.requestInterruption();self.worker.q.put(None);self.worker.wait()
        super().closeEvent(e)

def app(mode):
    a=QApplication.instance() or QApplication(sys.argv)
    a.setApplicationName('X5 Studio')
    a.setStyle('Fusion');a.setStyleSheet(STYLE)
    return a,Window(mode)
if __name__=='__main__':
    if len(sys.argv)>2:TASK=sys.argv[2]
    a,w=app(sys.argv[1] if len(sys.argv)>1 else 'A')
    w.show();sys.exit(a.exec())
