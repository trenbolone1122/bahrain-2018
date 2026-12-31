"""Pair the finished master and the reference on their complete 50 Hz clocks.
Both images are 1920x1080, unwarped. Use the reconstruction's audio, not a mix.
"""
import json, subprocess as sp
from pathlib import Path
import numpy as np, cv2
cv2.setNumThreads(1)
root=Path(__file__).resolve().parents[1]
scratch=root/"out"
scratch.mkdir(exist_ok=True)
reference=root/"reference/clip.mp4"
master=scratch/"race.mp4"
def probe(path):
    return json.loads(sp.check_output(["ffprobe","-v","error","-of","json","-show_streams",str(path)]))["streams"]
def verify(path,w,h,n):
    v=probe(path)[0]
    assert (v["width"],v["height"],v["avg_frame_rate"])==(w,h,"50/1")
    if path==reference:
        assert int(v["nb_frames"])>=n
    else:
        a=probe(path)[1]
        assert int(v["nb_frames"])==n and abs(float(a["duration"])-n/50)<.002
        assert v["pix_fmt"]=="yuv420p" and v["color_space"]=="bt709" and a["channels"]==2
def render():
    header=root/"art/comparison.png"
    n=1553; movie=master; out=scratch/"comparison.mp4"
    verify(reference,1920,1080,n)
    verify(movie,1920,1080,1594)
    text=",".join(f"drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf:fontcolor=0xd7dcdc:fontsize=31:x={j+1884}-tw:y=32:text='FRAME %{{n}}'" for j in (0,1920))
    graph=(f"[2:v]loop=loop={n-1}:size=1:start=0,settb=1/50,setpts=N,scale=out_color_matrix=bt709:out_range=tv,format=yuv420p,{text}[label];"
           f"[0:v]trim=end_frame={n},settb=1/50,setpts=N[ref];[1:v]trim=end_frame={n},settb=1/50,setpts=N[sim];"
           "[ref][sim]hstack=inputs=2:shortest=1[both];[label][both]vstack=inputs=2:shortest=1[frames]")
    sp.run(["ffmpeg","-v","error","-nostdin","-xerror","-filter_complex_threads","2","-threads","2","-i",reference,
            "-threads","2","-i",movie,"-threads","1","-framerate","50","-i",header,
            "-filter_complex",graph,"-map","[frames]","-map","1:a:0","-af",f"atrim=end={n/50},afade=t=out:st={n/50-.05}:d=0.05","-c:a","aac","-b:a","320k","-map_metadata","-1",
            "-c:v","libx264","-threads","3","-preset","veryfast","-profile:v","high","-level","5.1","-crf","15",
            "-g","50","-colorspace","bt709","-color_primaries","bt709","-color_trc","bt709","-pix_fmt","yuv420p",
            "-fps_mode","passthrough","-metadata","title=Bahrain | Original footage and 3D reconstruction",
            "-metadata","comment=Reference on left, independent reconstruction on right. Same source frame index. Reconstructed engine soundtrack.",
            "-movflags","+faststart","-y",out],check=True)
    verify(out,3840,1168,n)
    print("Encoded bytes",out.stat().st_size,flush=True)
    inspect(reference,movie,out,n)
def inspect(left,right,pair,n):
    # Decode all three in lockstep. Full picture areas, excluding only the added heading.
    def read(path):
        cap=cv2.VideoCapture(str(path),cv2.CAP_FFMPEG,[cv2.CAP_PROP_N_THREADS,1])
        assert cap.isOpened() and cap.get(cv2.CAP_PROP_FPS)==50
        return cap
    a,b,c=map(read,[left,right,pair])
    err=[]
    for f in range(n):
        assert a.grab() and b.grab() and c.grab()
        if f%7 and f not in [305,306,491,492,719,720,959,960,1093,1094,1096,1097,1553,1593,1594,n-1]:continue
        frames=[]
        for cap in (a,b,c):
            ok,v=cap.retrieve();assert ok and int(cap.get(cv2.CAP_PROP_POS_FRAMES))==f+1
            frames.append(v)
        l,r,match=frames;error=[]
        for x,original in [(0,l),(1920,r)]:
            check=match[88:,x:x+1920]
            assert check.shape==original.shape
            delta=np.mean(cv2.absdiff(check[::4,::4],original[::4,::4]))
            assert delta<6,(f,x,delta)
            error.append(float(delta))
        err.append([f,*error])
    assert not c.grab()
    for cap in (a,b,c):cap.release()
    (scratch/(pair.stem+"-check.json")).write_text(json.dumps(err))
    print("Paired verification:",len(err),"frames sampled, worst mean channel difference",np.max(np.array(err)[:,1:],axis=0))
if __name__=="__main__":render()
