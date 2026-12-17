"""Build a local MuJoCo loop against the installed package, with a Python fallback."""
import ctypes as ct
from pathlib import Path
import subprocess,sys,hashlib,os,tempfile
import mujoco as mj

def load():
    if sys.platform!='darwin' or not hasattr(mj.MjData,'_address'):return None
    src=Path(__file__).with_name('microstep.c')
    root=Path(mj.__file__).parent
    lib=root/f'libmujoco.{mj.__version__}.dylib'
    if not lib.exists():return None
    key=hashlib.sha256(src.read_bytes()+str(lib.resolve()).encode()).hexdigest()[:16]
    cache=src.parent/'__pycache__'
    cache.mkdir(exist_ok=True)
    target=cache/f'microstep-{key}.dylib'
    if not target.exists():
        with tempfile.TemporaryDirectory(dir=cache) as tmp:
            path=Path(tmp)/target.name
            subprocess.run(['clang','-dynamiclib','-O3','-I'+str(root/'include'),str(src),str(lib),
                            '-Wl,-rpath,'+str(root),'-o',str(path)],check=True)
            os.replace(path,target)
    dll=ct.CDLL(str(target))
    if dll.header_version()!=mj.mj_version():return None
    ptr,i=ct.c_void_p,ct.c_int
    dll.advance64.argtypes=[ptr,ptr,i,i,i,i,i,ptr,ptr,i]
    dll.advance64.restype=i
    return dll.advance64

try: advance=load()
except (OSError,subprocess.SubprocessError): advance=None
