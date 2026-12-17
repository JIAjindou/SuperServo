"""Loopback-only click console. Simulation advances only on submitted actions."""
from control import *
from http.server import BaseHTTPRequestHandler, HTTPServer
import json,time,zlib,struct,base64,webbrowser,sys,secrets

def png(rgb):
    def block(name,b):
        return struct.pack('>I',len(b))+name+b+struct.pack('>I',zlib.crc32(name+b))
    h,w=rgb.shape[:2]
    return b'\x89PNG\r\n\x1a\n'+block(b'IHDR',struct.pack('>IIBBBBB',w,h,8,2,0,0,0))+block(b'IDAT',zlib.compress(b''.join(b'\0'+r.tobytes() for r in rgb),2))+block(b'IEND',b'')

class Session:
    def __init__(self,mode,height=360,task="fill_egg_holder"):
        self.b=Bench(mode,task)
        self.b.motion_speed=MOTION_SPEED
        self.r=mj.Renderer(self.b.m,height,height*3//2,max_geom=2000)
        self.new()

    def new(self):
        self.b.reset()
        self.key=secrets.token_hex(8)
        self.done=False
        logs=ROOT/'runs'
        if self.b.task!='fill_egg_holder':logs=logs/self.b.task
        logs.mkdir(exist_ok=True, parents=True)
        self.path=logs/(time.strftime('%Y%m%d_%H%M%S_')+self.b.mode+'_'+self.key+'.jsonl')
        self.log(['start'])

    def log(self,cmd,**metadata):
        b=self.b
        info=dict(b.state(),score=b.t.score,peak=b.peak,score28=b.at28,wall=time.time(),command=cmd,**metadata)
        with self.path.open('a') as f: f.write(json.dumps(info)+'\n')

    def views(self):
        images=[]
        for cam in ('top','front','side'):
            self.r.update_scene(self.b.d,camera=cam)
            images.append(base64.b64encode(png(self.r.render())).decode())
        return images

    def pick(self,i,cam,uv):
        b=self.b
        if b.mode=='A' or cam not in ('top','side') or b.goals[i] is None:
            raise ValueError('请选择就位')
        u,v=uv
        if not (0<=u<1 and 0<=v<1): raise ValueError('画面外')
        p=b.goals[i].copy()
        camera=b.d.camera(cam)
        R=camera.xmat.reshape(3,3)
        eye=camera.xpos
        scale=2*np.tan(np.deg2rad(b.m.camera(cam).fovy[0])/2)
        if cam=='top':
            # Unproject the first visible surface, never a hidden object.
            self.r.update_scene(b.d,camera=cam)
            self.r.enable_depth_rendering()
            try: depth=self.r.render()
            finally: self.r.disable_depth_rendering()
            h,w=depth.shape
            x,y=int(u*w),int(v*h)
            ray=R@np.array([(x+.5-w/2)*scale/h,(h/2-y-.5)*scale/h,-1])
            p[:2]=(eye+depth[y,x]*ray)[:2]
        else:
            # Intersect the selected image row with a vertical at goal XY.
            normal=R[:,1]+(.5-v)*scale*R[:,2]
            p[2]=eye[2]-normal[:2]@(p[:2]-eye[:2])/normal[2]
        return np.round(p*1000,1).tolist()

    def request(self,c,emit=None):
        b=self.b
        if c:
            if c['key']!=self.key or c['seq']!=b.actions: raise ValueError('刷新页面后重试')
            a=c['action']
            if a=='reset': self.new()
            elif self.done: raise ValueError('本轮已结束')
            elif a=='finish':
                self.done=True
                self.log(['finish'])
            else:
                value=c.get('value')
                if a in ('top','side'):
                    value=self.pick(c['arm'],a,value)
                    a='target'
                if emit:
                    b.t.frame=lambda t: emit({'frame':self.views()})
                try: b.act(c['arm'],a,value)
                finally: b.t.frame=None
                self.log([c['arm'],a,value])
        data=dict(b.state(),key=self.key,done=self.done,images=[])
        if self.done: data.update(score=b.t.score,peak=b.peak,score28=b.at28,log=self.path.name)
        data['images']=self.views()
        return data

class Handler(BaseHTTPRequestHandler):
    def reply(self,body,typ='application/json'):
        self.send_response(200)
        self.send_header('Content-Type',typ+'; charset=utf-8')
        self.send_header('Cache-Control','no-store')
        self.send_header('Content-Length',str(len(body)))
        self.end_headers()
        self.wfile.write(body)
    def do_GET(self):
        if self.path!='/': return self.send_error(404)
        self.reply((ROOT/'panel.html').read_bytes(),'text/html')
    def do_POST(self):
        if self.path!='/action' or self.headers.get('Origin')!=url or self.headers.get('Content-Type')!='application/json':
            return self.send_error(403)
        stream=self.headers.get('Accept')=='application/x-ndjson'
        def emit(obj):
            try: self.wfile.write((json.dumps(obj)+'\n').encode())
            except (BrokenPipeError,ConnectionResetError): pass
        if stream:
            self.send_response(200)
            self.send_header('Content-Type','application/x-ndjson')
            self.end_headers()
        try:
            n=int(self.headers['Content-Length'])
            if not 0<n<=2048: raise ValueError('size')
            data=session.request(json.loads(self.rfile.read(n)),emit if stream else None)
        except (ValueError,KeyError,TypeError,IndexError,ZeroDivisionError) as e:
            data={'error':str(e)}
        if stream: emit(data)
        else: self.reply(json.dumps(data).encode())

if __name__=='__main__':
    mode=sys.argv[1] if len(sys.argv)>1 else 'A'
    if mode not in ['A','CTC','PD','FF']: raise SystemExit('A | CTC | PD | FF')
    session=Session(mode)
    with HTTPServer(('127.0.0.1',0),Handler) as server:
        url='http://127.0.0.1:'+str(server.server_port)
        print(url,flush=True)
        if '--no-browser' not in sys.argv: webbrowser.open(url)
        try: server.serve_forever()
        except KeyboardInterrupt: pass
        finally: session.r.close()
