from pathlib import Path
import numpy as np,sys,subprocess as sp,os,json,hashlib,shutil,csv
j=Path(os.environ['BH_JOB']);out=j/'return';jobs=j.parent;kind=sys.argv[1]
read=lambda p:json.loads(p.read_text())
def save(p,d):p.write_text(json.dumps(d,indent=2,allow_nan=False))
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def run(profile,*args):sp.run(['/env/'+profile+'/bin/python','-Bu',*map(str,args)],check=True)
race=jobs/'physfit02/race.npz';links=jobs/'linksrace01/race_links.npz'
film=jobs/'filmwake02/fx/displacement.npz'
master=read(jobs/'motionstage01/return/composition.json')
assert sha(race)==master['sha256']['physics']=='b042619bc462776bc6583934c7edb4cd128731f8b7f0f931b94bed2a543475ab'
assert sha(links)==master['sha256']['links']=='40b6f5cbe3a5fce2f73a3f20a4ba87da9a0d4cfce5e13cf193adab8896269c9c'
marker=read(film.with_name('displacement-verified.json'))
assert marker['ok'] and sha(film)==marker['sha256']=='ebb9607059fe8d1bef5c36a7edfbcd93773893edc1b3a25f793d767401be6ab7'
assert marker['source']==sha(race) and read(film.parent.parent/'result.json')['ok']
def water():
    main=kind=='primary'
    fx=j/'fx';fx.mkdir()
    root=Path('setup/warpfx/newwake')
    extra=[] if main else ['--traffic']
    local=Path('/tmp')/j.name;local.mkdir()
    run('sim',root.parent/'smoke.py','--device','cuda:0','--out',out/'warp.json')
    sm=read(out/'warp.json')
    assert sm['status']=='PASS' and sm['cuda']['is_cuda'] and sm['cuda']['repeat_bitwise']
    print('COMMIT device-fixture-verified',flush=True)
    run('sim',root/'solve.py','--cache',race,'--film',film,'--out',local,'--packets',2450000 if main else 3000000,*extra)
    for path in local.glob('*.json'):shutil.copyfile(path,out/path.name)
    rec=read(out/'spray.json');probe=read(out/'wake_probe.json')
    assert probe['status']=='PASS' and probe['repeat_bitwise'] and probe['dry_bypasses']==32 and probe['is_cuda']
    assert rec['status']=='PASS' and rec['is_cuda'] and all(rec['checks'].values())
    assert rec['traffic']!=main and rec['frames']==1094 and rec['integrated_hz']==240
    assert rec['water']['missed_intervals']==0 and abs(rec['water']['represented_l']-marker[kind]['airborne_l'])<.00001
    if main:shutil.copyfile(film,out/'displacement.npz');shutil.copyfile(film.with_name('displacement-verified.json'),out/'displacement-verified.json')
    raw=local/'droplets.npz'
    with np.load(raw,allow_pickle=False) as c:
        times=c['t'];offsets=c['offsets'];ids=c['ids'];points=c['points'];ve=c['velocities']
        wt=c['packet_l'];phase=c['emission_kind']
        with (out/'sampled_frames.csv').open('w') as f:
            w=csv.writer(f);w.writerow(['stage_frame','race_s','live_packets','fan_packets','mist_packets','active_packet_l','mean_speed_mps','min_world_z_m','max_world_z_m'])
            for i,t in enumerate(times):
                s=slice(offsets[i],offsets[i+1]);ix=ids[s];a=phase[ix]
                w.writerow([i,t,len(ix),int((a==0).sum()),int((a==1).sum()),wt[ix].sum(dtype=float),np.linalg.norm(ve[s],axis=1).mean(),points[s,2].min(),points[s,2].max()])
        ix=np.linspace(0,len(wt)-1,8192,dtype=int)
        np.savez_compressed(out/'emissions_sample.npz',**{k:c[k][ix] for k in ('emission_ids','source_interval','emitter','emission_kind','birth_s','lifetime_s','diameter_m','depth_mm','impact_age_s','launch_position','launch_velocity','packet_l','count')},car=c['car'],wheel=c['wheel'])
    shutil.copyfile(raw,fx/raw.name)
    a=sha(raw);assert a==sha(fx/raw.name)
    save(out/'provenance.json',dict(water_sha256=marker['sha256'],physics_sha256=sha(race),links_sha256=sha(links),raw_sha256=a,raw_bytes=raw.stat().st_size,group=kind,emission_sample='8192 equally spaced emission IDs, inclusive endpoints'))
    print('COMMIT particle-cache-verified',flush=True)
    run('usd',root/'author.py',raw,'--out',local/'spray.usdc','--grains',3,'--filaments',4,'--max-gb',16,'--veil','--veil-rgb',.5,.54,.6,*extra)
    for name in ['spray.usdc','spray.film.json']:
        shutil.copyfile(local/name,fx/name)
        assert (local/name).stat().st_size==(fx/name).stat().st_size
    run('usd',root/'author.py',fx/'spray.usdc','--verify-only','--veil',*extra)
    shutil.copyfile(fx/'spray.film.json',out/'spray.film.json')
    print('USD REOPENED',kind,rec['emitted'],rec['ground_hits'],flush=True)
def inspect():
    from pxr import Usd,UsdGeom,UsdShade
    result={}
    for label in ['ogstraightvaluesmaster03','ogstraightvaluesmasterverge02','ogstraightvaluesmastercrest02','raceonboard01','veilstage01','terrainfinish0202']:
        d=jobs/label
        doc={'ok':read(d/'result.json')['ok'],'files':[p.name for p in d.iterdir()][:50]}
        result[label]=doc
        if (d/'return/probe.json').exists():
            doc['probes']=[{k:v for k,v in a.items() if k!='frames'} for a in read(d/'return/probe.json')]
        print(label,doc,flush=True)
        save(out/'stages.json',result)
    st=Usd.Stage.Open(str(jobs/'ogstraightvaluesmaster03/master.usdc'))
    assert st and not st.GetCompositionErrors()
    def children(path):
        p=st.GetPrimAtPath(path)
        return [c.GetName() for c in p.GetChildren()] if p else []
    paths=['/World','/World/Track','/World/Cars','/World/Cars/W09_44/Aero/Front','/World/Cars/W09_44/Aero/Front/PlateL','/World/Traffic']
    geo={p:children(p) for p in paths}
    for p in paths:print(p,geo[p][:65],flush=True)
    samples={}
    for asset in ['W09_44','MCL33_14','VJM11_31','RS18_27']:
        path='/World/Cars/'+asset
        p=st.GetPrimAtPath(path)
        rec=dict(variants={k:p.GetVariantSet(k).GetVariantSelection() for k in p.GetVariantSets().GetNames()},wings={})
        for side in ['PlateL','PlateR']:
            pt=st.GetPrimAtPath(path+'/Aero/Front/'+side)
            if not pt:continue
            b=UsdGeom.BBoxCache(400,['default','render','proxy']).ComputeRelativeBound(pt,p).ComputeAlignedBox()
            rec['wings'][side]=[list(b.GetMin()),list(b.GetMax())]
        samples[asset]=rec
    print('Wing and tyre geometry',samples,flush=True)
    save(out/'geometry.json',dict(prims=geo,cars=samples))
    for mode in ['dry','wet']:
        st.GetPrimAtPath('/World/Track').GetVariantSet('weather').SetVariantSelection(mode)
        surface={}
        for sec in ('Circuit','Pavement','Pits'):
            for m in st.GetPrimAtPath('/World/Track/'+sec+'/Looks').GetChildren():
                t=m.GetCustomDataByKey('bridge:finish')
                if t not in ('ASPHALT','ROADPAINT') or sec+t in surface:continue
                surface[sec+t]={'name':str(m.GetPath()),'children':children(str(m.GetPath())),'nodes':[(str(a.GetPath()),str(a.Get()),str(a.GetConnections())) for x in Usd.PrimRange(m) for a in x.GetAttributes() if a.GetName().startswith('inputs:')]}
        save(out/(mode+'-materials.json'),surface)
if kind in ['primary','traffic']:water()
elif kind=='inspect':inspect()
else:
    import importlib
    importlib.import_module(kind).build(j,kind)
