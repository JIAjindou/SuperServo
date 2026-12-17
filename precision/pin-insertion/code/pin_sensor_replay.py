"""Replay saved sensor views on the simulation clock. Preserve all waits after time zero."""
from pathlib import Path
import sys,json,subprocess
import numpy as np
import imageio_ffmpeg as ff
def render(path):
    events=list(map(json.loads,(path/'events.jsonl').read_text().splitlines()))
    assert events[-1]['event']=='end'
    frames=[e for e in events if e['event']=='frame']
    ts=np.array([round(e['sim_s']*500) for e in frames])
    wall=np.array([round(e['wall_s']*25) for e in frames])
    n=round(events[-1]['sim_s']*25)+1
    idx=np.searchsorted(ts,20*np.arange(n),side='right')-1
    assert idx.min()==0 and np.all(np.diff(wall)>=0)
    # ScreenVideo repeats the last rendered image up to the next 'frame' event.
    wall[0]=wall[1]-1
    chosen=wall[idx]
    first=int(chosen[0])
    fc=ff.get_ffmpeg_exe()
    dec=subprocess.Popen([fc,'-loglevel','error','-threads','2','-ss',str(first/25),'-i',str(path/'full.mp4'),'-vf','scale=1440:1080:flags=bicubic','-threads','2','-pix_fmt','yuv420p','-f','rawvideo','-'],stdout=subprocess.PIPE)
    dst=path/'simulation-1x.mp4'
    enc=subprocess.Popen([fc,'-v','error','-y','-f','rawvideo','-s','1440x1080','-pix_fmt','yuv420p','-r','25','-i','-','-c:v','libx264','-threads','2','-preset','veryfast','-crf','18','-movflags','+faststart',str(dst)],stdin=subprocess.PIPE)
    pos=first-1
    frame_size=1440*1080*3//2
    with dec.stdout,enc.stdin:
        for target in chosen:
            while pos<target:
                data=dec.stdout.read(frame_size)
                if len(data)!=frame_size:raise RuntimeError(pos)
                pos+=1
            enc.stdin.write(data)
        while dec.stdout.read(frame_size):pass
    assert dec.wait()==0 and enc.wait()==0
    stats=ff.count_frames_and_secs(str(dst))
    assert stats[0]==n
    print(dst,stats,flush=True)
if __name__=='__main__':render(Path(sys.argv[1]))
