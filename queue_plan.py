"""Frame assignments are in source picture numbers; the two views share a world-space clock."""
import argparse,json,re
from pathlib import Path
root=Path(__file__).resolve().parent
spec=[
    # First, stop, seconds of exposure, linear exposure. Fixed within a camera.
    (0,306,.009,1.30),
    (306,492,.007,1.68),
    (492,720,.0065,1.46),
    (720,960,.008,1.54),
    (960,1094,.008,1.66),
    (1097,1594,.0095,1.53),
]
def shot(f,r):
    return next(i for i,(a,b,_,_) in enumerate(spec) if a<=f<b and (i==5)==r)
def frames_for(f,width,spp,r=None):
    if r is None:r=f>=1097
    i=shot(f,r)
    return [f,width,spp,int(r),spec[i][2],spec[i][3]]
def plan(mode,w,spp,snapshot,custom):
    if mode=="final":
        assert re.fullmatch("[0-9a-f]{64}",snapshot) and w==1920 and spp>=128
        # Round-robin blocks distribute the expensive long lenses and traffic evenly.
        groups=[[] for _ in range(4)]
        totals=[0]*4
        for i,(a,b,dt,ev) in enumerate(spec):
            for bottom in range(a,b,50):
                idx=min(range(4),key=lambda n:totals[n])
                end=min(bottom+50,b)
                groups[idx].extend(frames_for(f,w,spp,i==5) for f in range(bottom,end))
                totals[idx]+=end-bottom
        allids=[(q[3],q[0]) for group in groups for q in group]
        assert len(set(allids))==len(allids)==1591
    else:
        bymode={
            "look":[[75,165,252,287],[324,409,490,542],[611,697,850,1010],[1132,1204,1293,1488]],
            "cabin":[[1117,1150,1190,1204],[1220,1249,1280,1302],[1328,1359,1400,1430],[1454,1486,1506,1540]],
            "match":[[0,49,90,122,165,190,218,240,260,274,286,299,305],
                     [306,330,352,389,418,457,491,492,511,545,590,631,666,718],
                     [720,741,779,801,837,872,897,920,948,959,960,997,1041,1077],
                     [1111,1153,1194,1205,1224,1256,1297,1322,1366,1419,1455,1498,1530,1559]],
            "sequence":[range(k,k+35) for k in (248,462,1181,1465)],
            "detail":[[230],[505],[825],[1240]]
        }
        ids=bymode[mode] if not custom else [[int(f) for f in lane.split(",")] for lane in custom.split("/")]
        groups=[[frames_for(f,w,spp) for f in row] for row in ids]
    assert all(len(set(j[0] for j in g))==len(g) for g in groups)
    return [dict(mode=mode,queue=s,approved=snapshot) for s in groups]
if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("label");p.add_argument("mode",choices=("look","match","sequence","detail","final","cabin"))
    p.add_argument("--width",type=int,default=1920);p.add_argument("--spp",type=int,default=96)
    p.add_argument("--snapshot",default="");p.add_argument("--frames",default="")
    args=p.parse_args()
    assert re.fullmatch("[a-z0-9-]+",args.label)
    runs=plan(args.mode,args.width,args.spp,args.snapshot,args.frames)
    assert 1<=len(runs)<=4
    target=root/"qa"/(args.label+".json")
    with target.open("x") as f:json.dump(runs,f,indent=2)
    print("Plans",[(i,len(j["queue"])) for i,j in enumerate(runs)],"at",target)
    target.parent.mkdir(exist_ok=True)
