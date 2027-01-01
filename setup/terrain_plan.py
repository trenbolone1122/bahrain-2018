"""Print the two-shot replacement plan. This command never launches work."""
import argparse
import json
from master_plan import plan as control

def schedule(verge,crest):
    # Every shard has one stage. The split at 960 is the camera cut, not
    # a material switch in a continuous shot.
    batches={}
    spans={}
    terrain={'verge':'ogstraightvaluesmasterverge'+verge,
             'crest':'ogstraightvaluesmastercrest'+crest}
    for kind,tag,begin,end,counts in (
        ('verge',verge,720,960,[4,3,3]),('crest',crest,960,1061,[3,2])):
        total=sum(counts)
        edges=[begin+round((end-begin)*i/total) for i in range(total+1)]
        offset=0
        for group,count in enumerate(counts):
            # The selected gravel runs have a fresh, write-once job prefix.
            name='master'+kind+tag+('r' if kind=='crest' else '')+chr(97+group)
            ranges=[]
            for lane in range(count):
                a,b=edges[offset:offset+2]
                spans[name+'-'+str(lane)]=(a,b)
                ranges.append(list(range(a,b)))
                offset+=1
            batches[name]=dict(source=terrain[kind],ranges=ranges,assign=[0]*count,
                spp=32,subframes=8,trackside_optics=True,master=True)
    assert len(spans)==15
    assert [i for a,b in spans.values() for i in range(a,b)]==list(range(720,1061))
    parts=list(control['parts'])
    parts[4]='masterfinish06-part-04'
    items=[]
    bounds=[720,767,850,914,990,1061]
    for i,(a,b) in enumerate(zip(bounds,bounds[1:]),11):
        parts[i]=f'terrainpart{verge}{crest}-{i:02d}'
        starts={worker:min(b,v)-1 for worker,(u,v) in spans.items() if v>a and u<b}
        items.append(dict(name=parts[i],range=[a,b],bases=list(starts),lamps=['lamprushlive01'],
                          checkpoints=starts))
    keep=[w for w in control['base_workers'] if w not in ('masterlivefast01-1','masterlivefast01-2')]
    finish=dict(control,parts=parts,base_workers=keep+list(spans),terrain=terrain)
    return dict(batches=batches,sections=dict(items=items),finish=finish,
                after=','.join([*spans,*parts[11:16]]))

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('field',nargs='?',default='all')
    ap.add_argument('--verge',default='02');ap.add_argument('--crest',default='02')
    args=ap.parse_args()
    assert all(k.isdigit() and len(k)==2 for k in (args.verge,args.crest))
    data=schedule(args.verge,args.crest)
    if args.field in data['batches']:result=data['batches'][args.field]
    else:result=data if args.field=='all' else data[args.field]
    print(result if isinstance(result,str) else json.dumps(result,separators=(',',':')))
