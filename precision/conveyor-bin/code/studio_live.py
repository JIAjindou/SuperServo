"""Display-only OpenGL pass. Mesh transforms follow MuJoCo, including the free card."""
import moderngl as gl
import mujoco as mj
import numpy as np
import trimesh
from PIL import Image
from pathlib import Path

def unit(x):
    return x/np.linalg.norm(x)

def view(eye,center):
    z=unit(eye-center)
    x=unit(np.cross([0,0,1],z))
    r=np.array([x,np.cross(z,x),z])
    return transform(r,-r@eye)

def transform(r,t):
    a=np.eye(4)
    a[:3,:3]=r.reshape(3,3)
    a[:3,3]=t
    return a

def matrix(u,m):
    u.write(m.T.astype('f').tobytes())

near,far=.01,5.
def perspective(fovy):
    f=1/np.tan(np.deg2rad(fovy/2))
    return np.array([[.75*f,0,0,0],[0,f,0,0],[0,0,(far+near)/(near-far),2*far*near/(near-far)],[0,0,-1,0]])

vs="""#version 330
uniform mat4 M,VP,S;
in vec3 p,n;
in vec2 uv;
out vec3 P,N,Q,L;
out vec2 U;
void main(){
 vec4 w=M*vec4(p,1);
 L=p;P=w.xyz;N=mat3(M)*n;U=uv;Q=(S*w).xyz*.5+.5;
 gl_Position=VP*w;
}"""
fs="""#version 330
in vec3 P,N,Q,L;
in vec2 U;
uniform sampler2D tex;
uniform sampler2DShadow shadowMap;
uniform vec3 eye,tint;
uniform float metal,rough,glow;
out vec4 color;
void main(){
 vec3 a=pow(texture(tex,U).rgb*tint,vec3(2.2));
 vec3 n=normalize(N),v=normalize(eye-P),l=normalize(vec3(.36,-.55,1.));
 float sh=0.;
 for(int i=-3;i<=3;i++)for(int j=-3;j<=3;j++)
 sh+=texture(shadowMap,Q+vec3(vec2(i,j)/1320.,-.00078))/49.;
 float nl=max(dot(n,l),0.);
 vec3 r=reflect(-v,n);
 float edge=pow(1.-abs(dot(n,v)),4.);
 vec3 key=vec3(1,.93,.83)*nl*sh*1.35;
 vec3 fill=vec3(.34,.46,.61)*(.76+.38*n.z)+vec3(.36,.56,.8)*max(dot(n,normalize(vec3(-1,1,.5))),0.);
 vec3 base=a*(key+fill+max(glow,0.));
 vec3 spec=mix(vec3(.045),a,metal);
 float b=pow(max(dot(n,normalize(v+l)),0.),mix(120.,12.,rough));
 vec3 strips=vec3(.68,.85,1.)*smoothstep(.73,.98,r.y)+vec3(1,.86,.69)*smoothstep(.82,.99,r.x);
 if(metal>.69 && glow<0.){
    // Directional machining marks in local coordinates, fixed to the part.
    float t=(L.x*.92+L.y*.16+L.z*.98)*1000.;
    float grain=.5*sin(t*4.1+.4*sin(t*7.3))+.3*sin(t*8.7)+.2*sin(t*13.8);
    float broad=.5+.5*cos(t*.71);
    float aniso=1.+.060*grain+.026*broad;
    // Blurred reflection of long studio lights and the dark flags between them.
    vec3 probe=normalize(r+vec3(.28,.26,.18)*(P-vec3(.42,0.,.1)));
    float u=dot(probe,normalize(vec3(.32,.9,.31)));
    float band=exp(-pow(abs((u-.356)/.071),2.));
    float rim=exp(-pow(abs((u-.087)/.034),2.));
    float side=exp(-pow(abs((probe.z+.53)/.105),2.));
    vec3 env=vec3(.15,.18,.22)+vec3(.65,.77,.94)*(.36+.33*probe.z)
            +vec3(1.,.94,.82)*band*1.8+vec3(.65,.82,1.)*rim*1.45
            +vec3(.88,.92,1.)*side*1.4;
    float flag=1.-.71*exp(-pow(abs((u-.215)/.065),2.));
    float ao=(.21+.79*sh)*(.54+.46*abs(n.z));
    base=a*(.13*key+.14*fill+vec3(.10))*ao;
    spec=mix(a,vec3(.88),.19*edge);
    strips=env*flag*aniso*ao*.69;
    b*=.25;
 }
 if(glow<-.5){
    float radius=length((P.xy-vec2(.42,0))*vec2(1.,.85));
    base*=.36+1.08*exp(-4.*radius*radius);
 }
 vec3 c=base+spec*(strips*(1.5-rough)+b*sh*2.)+edge*vec3(.09,.14,.19);
 c=c*(2.51*c+.03)/(c*(2.43*c+.59)+.14);
 color=vec4(pow(clamp(c,0.,1.),vec3(.4545)),1.);
}"""

class Studio:
    def __init__(self,m,preview=False,keep_size=False,hd=False,background=None):
        self.conveyor=mj.mj_name2id(m,mj.mjtObj.mjOBJ_BODY,'Conveyor')>=0
        self.metal=background is not None or mj.mj_name2id(m,mj.mjtObj.mjOBJ_BODY,'Twin')>=0
        c=self.ctx=gl.create_standalone_context(require=330)
        c.enable(gl.DEPTH_TEST)
        self.m=m
        self.parts=[]
        self.preview=preview
        shader=fs
        if preview:
            shader=fs.replace('int i=-3;i<=3','int i=-1;i<=1').replace('int j=-3;j<=3','int j=-1;j<=1').replace('/49.;','/9.;').replace('/1320.','/512.')
        self.prog=c.program(vertex_shader=vs,fragment_shader=shader)
        self.prog['shadowMap']=1
        self.depth=c.program(vertex_shader=vs,fragment_shader='#version 330\nvoid main(){}')
        self.shadow=c.depth_texture((1536,1536) if hd else (768,768) if preview else (2048,2048))
        self.shadow.repeat_x=self.shadow.repeat_y=False
        self.sfb=c.framebuffer(depth_attachment=self.shadow)
        center=np.array([.4,-.06,.12])
        self.S=np.diag([1.7,1.7,-.6,1])@view(center+[.36,-.55,1],center)
        matrix(self.prog['S'],self.S)
        self.buffers=[]
        for size in ([(960,720)]*3 if hd else [(960,720),(480,360),(480,360)] if self.metal and (not preview or keep_size) else [(768,576),(384,288),(384,288)]):
            self.buffers.append((c.simple_framebuffer(size,samples=0 if preview or len(self.buffers)==1 else 4),c.simple_framebuffer(size)))
        self.wrist_id=mj.mj_name2id(m,mj.mjtObj.mjOBJ_CAMERA,'wrist')
        if self.wrist_id>=0:
            size=(960,720) if hd else (640,480)
            self.buffers.append((c.simple_framebuffer(size),c.simple_framebuffer(size)))
        white=c.texture((1,1),3,b'\xff'*3)
        for j in range(m.ngeom):
            g=m.geom(j)
            if g.group[0] not in (0,2) or g.name in ('cardVisual','boardVisual'):continue
            metal,rough,glow=.13,.54,0
            if g.type[0]!=mj.mjtGeom.mjGEOM_MESH:
                if g.type[0]==mj.mjtGeom.mjGEOM_CYLINDER:
                    obj=trimesh.creation.cylinder(radius=g.size[0],height=2*g.size[1],sections=24)
                else:obj=trimesh.creation.box(extents=g.size*2)
                v=obj.triangles.reshape(-1,3)
                n=np.repeat(obj.face_normals,3,axis=0)
                f=np.arange(len(v))
                col=(.18,.218,.255) if g.name=='bench' else (.24,.29,.34)
            else:
                mesh=m.mesh(g.dataid[0])
                v=m.mesh_vert[mesh.vertadr[0]:mesh.vertadr[0]+mesh.vertnum[0]]
                sl=slice(mesh.faceadr[0],mesh.faceadr[0]+mesh.facenum[0])
                f=m.mesh_face[sl].flatten()
                n=m.mesh_normal[m.mesh_normaladr[g.dataid[0]]+m.mesh_facenormal[sl].flatten()]
                v=v[f];f=np.arange(len(v))
                if self.metal and g.group[0]==0:
                    tri=v.reshape(-1,3,3)
                    normal=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
                    normal/=np.maximum(np.linalg.norm(normal,axis=1,keepdims=True),1e-12)
                    n=np.repeat(normal,3,axis=0)
                col=m.material(g.matid[0]).rgba[:3]
            if self.metal and g.matid[0]>=0:
                mat=m.material(g.matid[0])
                if mat.name in ('bed','tool','mill','bolt','blue','copper','amber'):
                    col={'bed':(.143,.178,.218),'tool':(.265,.297,.336),'mill':(.67,.69,.71),
                         'bolt':(.105,.137,.163),'blue':(.04,.54,.84),'copper':(.94,.36,.13),
                         'amber':(.95,.72,.19)}[mat.name]
                    if mat.name=='bed':metal,rough,glow=.08,.78,-1
                    else:metal,rough,glow=.78,.27,-.1
            self.add(j,v,n,np.zeros((len(v),2)),f,white,col,metal,rough,glow)
        if background is not None:background(self,white)
        if self.metal:return
        for name,file in [('gpu','graphics-card-with-fans-6af50057'),('mainboard','atx-motherboard-7794769f')]:
            scene=trimesh.load_scene(Path('assets/gpu')/(file+'.glb'),process=False)
            cache={}
            for node in scene.graph.nodes_geometry:
                T,key=scene.graph[node]
                obj=scene.geometry[key]
                A=np.array([[1,0,0],[0,0,-1],[0,1,0]])@T[:3]
                v=obj.vertices@A[:,:3].T+A[:,3]
                if name=='gpu' and node.startswith('Printed circuit board') and mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,'matchedPCB0')>=0:
                    from pcb_variant import profile
                    v=profile(v*1000)/1000
                if name=='gpu' and node=='Slot bracket' and mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,'matchedPCB0')>=0:
                    from pcb_variant import bracket
                    v=bracket(v*1000)/1000
                n=obj.vertex_normals@np.linalg.inv(A[:,:3])
                mat=obj.visual.material
                img=mat.emissiveTexture or mat.baseColorTexture
                if id(img) not in cache:
                    if img is None:cache[id(img)]=white
                    else:
                        pic=img.convert('RGB').transpose(Image.Transpose.FLIP_TOP_BOTTOM)
                        pic.thumbnail((1024,1024))
                        tex=c.texture(pic.size,3,pic.tobytes())
                        tex.build_mipmaps()
                        cache[id(img)]=tex
                tint=mat.baseColorFactor
                self.add(-1-m.body(name).id,v,n,obj.visual.uv,obj.faces,cache[id(img)],
                         (1,1,1) if tint is None else tint[:3]/255,
                         1 if mat.metallicFactor is None else mat.metallicFactor,
                         mat.roughnessFactor or .4,1.6 if mat.emissiveFactor is not None else 0)
    def add(self,j,v,n,uv,f,tex,col,metal,rough,glow):
        c=self.ctx
        b=c.buffer(np.c_[v,n,uv].astype('f').tobytes())
        idx=c.buffer(np.asarray(f,'i').tobytes())
        a=c.vertex_array(self.prog,[(b,'3f 3f 2f','p','n','uv')],idx)
        z=c.vertex_array(self.depth,[(b,'3f 20x','p')],idx)
        self.parts.append((j,a,z,tex,tuple(col),metal,rough,glow))
    def render(self,d):
        self.sfb.use()
        self.sfb.clear()
        matrix(self.depth['VP'],self.S)
        poses={}
        for j,a,z,*_ in self.parts:
            if j not in poses:
                poses[j]=transform(d.geom_xmat[j],d.geom_xpos[j]) if j>=0 else transform(d.xmat[-1-j],d.xpos[-1-j])
            matrix(self.depth['M'],poses[j])
            z.render()
        self.shadow.use(1)
        p=self.prog
        cameras=[([.78,-.90,.79],[.41,-.075,.165]),(d.cam_xpos[0],None),([.65,-.32,.30],[.46,.07,.09])]
        if self.metal:
            cameras=[([1.23,-.43,.80],[.42,0,.134]),(d.cam_xpos[0],None),(d.cam_xpos[2],None)]
        if self.conveyor:
            cameras[0]=([.985,-.375,.68],[.438,-.118,.088])
        if getattr(self,'payload',False):
            cameras[0]=(d.cam_xpos[1],None)
            cameras[2]=(d.cam_xpos[2],None)
        if self.wrist_id>=0 and (not self.preview or getattr(self,'payload',False)):
            cameras.append((d.cam_xpos[self.wrist_id],None))
        for k,(eye,target) in enumerate(cameras):
            eye=np.asarray(eye)
            if target is None:
                cam=(1,0,2,self.wrist_id)[k]
                R=d.cam_xmat[cam].reshape(3,3).T
                vp=perspective(self.m.cam_fovy[cam])@transform(R,-R@eye)
            else:vp=perspective(32)@view(eye,np.asarray(target))
            fb,res=self.buffers[k]
            fb.use();fb.clear(.055,.08,.105,1)
            matrix(p['VP'],vp)
            p['eye']=tuple(eye)
            for j,a,z,tex,col,metal,rough,glow in self.parts:
                matrix(p['M'],poses[j])
                tex.use(0)
                p['tint']=col;p['metal']=metal;p['rough']=rough;p['glow']=glow
                a.render()
            self.ctx.copy_framebuffer(res,fb)
            if k==1:
                depth=np.frombuffer(res.read(attachment=-1,components=1,dtype='f4'),np.float32).reshape(res.height,res.width)[::-1]
                self.depth_mm=1000*near*far/(far-depth.astype(float)*(far-near))
            yield Image.frombytes('RGB',res.size,res.read(),'raw','RGB',0,-1)
