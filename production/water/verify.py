"""Offline checks. Only the full membership audit needs NumPy. No rendering or downloads."""
import argparse, csv, hashlib, io, json, math, statistics, zipfile
from pathlib import Path

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1] if (HERE/'records').is_dir() else None

def need(condition,message):
    if not condition:raise ValueError(message)
def sha(f):return hashlib.file_digest(f,'sha256').hexdigest()
def filehash(path):
    with path.open('rb') as f:return sha(f)
def records(blob):return list(csv.DictReader(io.StringIO(blob.decode('utf-8'))))
def tables(summary,rows):
    need([int(r['clip_frame']) for r in rows]==list(range(56,320)),'Wet timeline')
    for j,r in enumerate(rows,56):
        side=j<160
        need(r['view']==('side' if side else 'onboard'),'Shot at '+str(j))
        need(int(r['source_frame'])==(j+800 if side else j-160+1114),'Source at '+str(j))
        need(int(r['stage_frame'])==(j+800 if side else j-160),'Stage at '+str(j))
        need(int(r['tyre_total'])==int(r['tyre_fan'])+int(r['tyre_mist'])==
             int(r['primary_active_samples'])+int(r['traffic_active_samples']),'Tyre count')
        need(int(r['combined'])==int(r['tyre_total'])+int(r['rain']),'Storm count')
        need(abs(float(r['active_l'])-float(r['fan_l'])-float(r['mist_l']))<1.e-7,'Water weights')
        need(abs(float(r['active_l'])-float(r['primary_live_litres'])-float(r['traffic_live_litres']))<1.e-7,'Group weights')
    cut=summary['cut']
    for view,group,data in [('side',summary['views']['side'],rows[:104]),
                            ('onboard',summary['views']['onboard'],rows[104:]),('cut',cut,rows)]:
        for key in ('tyre_fan','tyre_mist','tyre_total','rain','combined'):
            v=[int(s[key]) for s in data];stats=group[key]
            need((min(v),max(v),sum(v),statistics.median(v))==
                 (stats['min'],stats['peak'],stats['observations'],stats['median']),view+' '+key)
            need(math.isclose(statistics.mean(v),stats['mean']),view+' '+key+' mean')
        need(int(max(data,key=lambda x:int(x['combined']))['clip_frame'])==group['peak_combined_frame'],'Peak locator')
        if view=='cut':continue
        src=summary['cache'][view]
        need(src['hz']==240 and src['device']['is_cuda'] and src['device']['warp_version']=='1.19.0','CUDA source')
        need(all(g['repeat_bitwise'] and g['probe']==2048 for g in src['groups']),'CUDA repeatability')
        need(sum(g['trajectories'] for g in group['groups'].values())==group['unique_spray'],'Contribution total')
    base=summary['film']
    need(base['hz']==120 and len(base['cars'])==14 and len(base['corners'])==4,'Film')
    need(abs(base['swept_l']-base['ridge_l']-base['airborne_l'])<1.e-4,'Film balance')
    print('PASS: 104 wet side frames, 160 onboard frames; 120 Hz film, 240 Hz tyre spray.')

def verify_sources():
    path=HERE/'records'
    read=lambda k:json.loads((path/k).read_text())
    edit=read('edit.json');setup=read('setup.json')
    tables(read('summary.json'),records((path/'frames.csv').read_bytes()))
    layers=read('source-lock.json')
    for key,record in layers.items():need(filehash(ROOT/key)==record['published'],'Modified: '+key)
    need(filehash(ROOT/'rain/bts3.wav')==edit['audio_sha256'],'Stereo input')
    need(filehash(ROOT/'rain/wet_line.cpp')==edit['wipe_source_sha256'],'Wipe')
    timeline=records((path/'timeline.csv').read_bytes())
    need(len(timeline)==320 and edit['frames']==320 and edit['cut']==160,'Length')
    for i,r in enumerate(timeline):
        need(int(r['clip_frame'])==i and float(r['seconds'])==i/50.,'Clock')
        need(int(r['source'])==(i+800 if i<160 else i-160+1114),'Edit')
        need(r['shot']==('S4' if i<160 else 'ONBOARD'),'Camera')
    cols=[int(r['wet_columns']) for r in timeline]
    need(cols==sorted(cols) and sum(k<1920 for k in cols)==107 and sum(k>0 for k in cols)==264,'Slider')
    need(cols[:56]==[0]*56 and cols[107:]==[1920]*213,'Slider edges')
    for name,worker in [('side','bhxlayer35-fine'),('onboard','bhxlayer30-lens')]:
        ref=edit['reference'][name];p=setup[worker]
        need(all(p[k]==v for k,v in ref['parameters'].items()),'Pilot parameters')
        base=ref['renderer']
        need(base['mode']=='PathTracing' and base['spp']==32 and base['denoise'],'OVRTX settings')
        need(('skins' in p)==(name=='side') and ('cover' in p)==(name=='onboard'),'Optics')
    from run import graph,shots
    plan=graph()
    need(len(shots())==18 and all(s['key'] in plan for s in shots()),'Job plan')
    reference=read('reference.json')
    need([a['frame'] for p in reference.values() for a in p['samples']]==list(range(800,960)),'Side motion control')
    compare=read('host-check.json')
    need(compare['rows']==67584 and compare['kernel_sha256']==filehash(ROOT/'replay/r02/sideflow.py'),'Probe kernel')
    need(compare['mode']=='cpu' and all(g['absent']==0 and g['max_m']<.0005 for g in compare['groups']),'CPU probe')
    print('PASS:',len(layers),'source checks, 320 edit positions, 18 wet sections and both reference settings.')

def verify_archive(path,movie):
    import numpy as np
    with zipfile.ZipFile(path) as z:
        need(len(z.namelist())==len(set(z.namelist())),'Duplicate ZIP path')
        if 'SHA256SUMS' in z.namelist():
            entries=z.read('SHA256SUMS').decode().splitlines()
            need(len(entries)+1==len(z.namelist()),'Checksum inventory')
            covered=set()
            for line in entries:
                sig,key=line.split('  ',1)
                with z.open(key) as f:need(sha(f)==sig,'Digest '+key)
                covered.add(key)
            need(covered==set(z.namelist())-{'SHA256SUMS'},'Checksum coverage')
        else:need(z.testzip() is None,'CRC')
        load=lambda k:json.loads(z.read(k))
        raw=load('summary.json');rows=records(z.read('frames.csv'))
        tables(raw,rows)
        if ROOT:
            for file in ('frames.csv','summary.json','active-by-wheel.csv'):
                need(z.read(file)==(HERE/'records'/file).read_bytes(),'Repository data: '+file)
        def array(key):return np.load(io.BytesIO(z.read(key)),allow_pickle=False)
        with array('upstream/film/displacement.npz') as d:
            need(np.array_equal(d['airborne_l'],d['swept_l']-d['ridge_l']),'Displacement')
            need(np.all(d['swept_l']<=d['available_l']) and np.all(d['ridge_l']>=0),'Volume limits')
            need(abs(float(d['airborne_l'].sum(dtype='f8'))-raw['film']['airborne_l'])<1.e-7,'Film litres')
        need(hashlib.sha256(z.read('upstream/film/displacement.npz')).hexdigest()==raw['film']['sha256'],'Film hash')
        groups=('primary','traffic')
        cap=max(v['emitted'] for v in raw['base_launch'].values())*8
        weight=np.zeros(cap,dtype='f4')
        for g,name in enumerate(groups):
            with array('launch/'+name+'.npz') as table:
                keys=table['emission_ids'].astype('i8')
                kinds=table['emission_kind'];vol=table['packet_l']
                need(np.all(np.diff(keys)>0) and np.isin(kinds,[0,1]).all(),'Parent table')
                need(np.isfinite(table['launch_position']).all() and np.isfinite(table['launch_velocity']).all(),'Launch data')
                need(np.all(vol>0) and np.all(table['diameter_m']>0),'Launch scale')
                need(table['car'].tolist()==raw['base_launch'][name]['order'],'Emitter order')
                start=keys*8+4*g
                weight[start]=np.where(kinds==1,vol*.25,vol)
                for lane in (1,2,3):weight[start[kinds==1]+lane]=vol[kinds==1]*.25
        seen_all=np.zeros(cap,dtype=bool);storms=[]
        def expand(values):
            v=values.cumsum(dtype='i4')
            need(np.all(np.diff(v)>0),'Unsorted ID delta')
            return v
        def update(old,added,removed):
            rest=np.setdiff1d(old,removed,assume_unique=True)
            need(len(rest)+len(removed)==len(old),'Unmatched removal')
            y=np.sort(np.concatenate([rest,added]));need(np.all(np.diff(y)>0),'Duplicate active ID')
            return y
        for label,data in [('side',rows[:104]),('onboard',rows[104:])]:
            active=np.array([],dtype='<i4');rain=active.copy()
            seen=np.zeros(cap,dtype=bool);storm=[];summary=raw['views'][label]
            cache=load('cache/'+label+'/selected-world.json')
            for row,sample in zip(data,cache['frames'],strict=True):
                j=int(row['clip_frame'])
                with array('membership/%03d.npz'%j) as packet:
                    active=update(active,expand(packet['add']),expand(packet['remove']))
                    new=expand(packet['rain_add']);storm.append(new)
                    rain=update(rain,new,expand(packet['rain_remove']))
                need(len(active)==int(row['tyre_total']) and len(rain)==int(row['rain']),'Live counts')
                need([int(row[k]) for k in ('tyre_fan','tyre_mist','rain')]==sample['counts'],'Source counts')
                need(sample['sha256']==row['world_sha256'],'Sample hash')
                for group in groups:need(sample['motion'][group]==row[group+'_trajectory_sha256'],'Motion hash')
                for field,ids in [('tyre',active),('rain',rain)]:
                    need(hashlib.sha256(ids.astype('<i4',copy=False).tobytes()).hexdigest()==row[field+'_ids_sha256'],'IDs '+str(j))
                need(active[0]>=0 and active[-1]<cap and np.all(weight[active]>0),'Invalid trajectory lane')
                need(abs(float(weight[active].sum(dtype='f8'))-float(row['active_l']))<1.e-7,'Volume at '+str(j))
                seen[active]=True
            unique=np.unique(np.concatenate(storm))
            need(len(unique)==summary['unique_rain_seeds'],'Rain IDs')
            need(int(seen.sum())==summary['unique_spray'],'Spray IDs')
            need(int(seen.reshape(-1,4).any(axis=1).sum())==summary['unique_parents'],'Parent IDs')
            need(abs(float(weight[seen].sum(dtype='f8'))-summary['represented_active_sample_l'])<1.e-7,'Unique water')
            print('PASS:',label,int(seen.sum()),'spray trajectories and',len(unique),'rain seeds.')
            seen_all|=seen;storms.append(unique)
        cut=raw['cut']
        need(int(seen_all.sum())==cut['unique_spray'],'Cut spray IDs')
        need(len(np.unique(np.concatenate(storms)))==cut['unique_rain_seeds'],'Cut rain IDs')
        need(int(seen_all.reshape(-1,4).any(axis=1).sum())==cut['unique_parents'],'Cut parent IDs')
        need(np.array_equal(seen_all.reshape(-1,4).any(axis=1),(weight[::4]>0)),'Parent coverage')
        if 'render/shutters.csv' in z.namelist():
            shutters=records(z.read('render/shutters.csv'))
            need([(int(x['clip_frame']),int(x['sample'])) for x in shutters]==
                 [(j,k) for j in range(56,320) for k in range(8)],'Shutters')
            need(all(int(x['spp'])==32 and int(x['converged'])==1 for x in shutters),'Convergence')
            need(all((int(x['cover_beads'])>0)==(int(x['clip_frame'])>=160) for x in shutters),'Lens water')
            need(all((int(x['refraction_mesh_live'])>0)==(int(x['clip_frame'])<160) for x in shutters),'Side water')
            print('PASS:',len(shutters),'shutter records.')
        if movie:
            need(filehash(movie)==load('render/film.json')['sha256'],'Movie hash')
            print('PASS: delivered MP4 hash.')
        print('PASS: exact ID sets, launch weights and the full 56-wheel displacement ledger.')

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive',nargs='?',type=Path)
    parser.add_argument('--movie',type=Path)
    opt=parser.parse_args()
    if ROOT:verify_sources()
    if opt.archive:verify_archive(opt.archive,opt.movie)
    elif not ROOT or opt.movie:parser.error('Supply the simulation ZIP path.')
