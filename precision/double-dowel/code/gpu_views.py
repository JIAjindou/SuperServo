"""Fixed RGB stereo pair looking at the exposed connector. No object tracking."""
import numpy as np
import mujoco as mj

def set_views(m):
    for name,eye,target,fovy in [('front',[.12,-.82,.103],[.43,-.23,.10],30),
                                 ('side',[.13,.43,.139],[.43,-.14,.113],31)]:
        i=m.camera(name).id
        z=np.subtract(eye,target);z/=np.linalg.norm(z)
        x=np.cross([0,0,1],z);x/=np.linalg.norm(x)
        m.cam_pos[i]=eye
        m.cam_fovy[i]=fovy
        mj.mju_mat2Quat(m.cam_quat[i],np.array([x,np.cross(z,x),z]).T.ravel())
