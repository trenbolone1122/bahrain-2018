"""Schedules for the independent wet replay. Each output slot gets its own exposure."""
import argparse, json, re
from pathlib import Path

def plan(label,mode,spp,approved):
    assert re.fullmatch(r"wet[a-z0-9-]+",label) and spp>0
    if mode=="final":
        assert re.fullmatch("[a-f0-9]{64}",approved) and spp>=512
        groups=[range(k,k+120) for k in range(0,480,120)]
    elif mode=="sequence":
        groups=[range(k,k+20) for k in (110,130,270,290)]
    elif label.startswith("wetpair"):
        groups=[[45,76,104,122,134,147,171,195],[205,236,264,282,294,307,331,355],
                [412,364,373,384,394,405,415,425],[431,439,447,455,462,470,474,479]]
    else:
        groups=[[0,30,55,85,122,165,199],[200,215,245,282,300,325,359],
                [360,365,373,381,395,408,421],[430,439,451,458,466,473,479]]
    return [dict(mode=mode,queue=[[i,1920,spp,1,.0095,1.53] for i in frames],approved=approved) for frames in groups]

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("name");p.add_argument("mode",choices=["look","final","sequence"])
    p.add_argument("--spp",type=int,default=512);p.add_argument("--snapshot",default="")
    q=p.parse_args()
    tasks=plan(q.name,q.mode,q.spp,q.snapshot)
    with (Path(__file__).parent/"qa"/(q.name+".json")).open("x") as target:json.dump(tasks,target,indent=2)
    print(q.name, q.mode, [len(t["queue"]) for t in tasks],q.spp,"samples")
    (Path(__file__).parent/"qa").mkdir(exist_ok=True)
