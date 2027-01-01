"""Develop continuous film and independently illuminated airborne optical depth."""
from pathlib import Path
import os,json,csv,hashlib,subprocess as sp,tempfile,time
import numpy as np
from scipy.ndimage import uniform_filter,gaussian_filter,maximum_filter
from PIL import Image
from wet_response import job,jobs,out,read,idx,sha,lum,expose,compile_sensor,lamps,load_manifest,combine,frames_for,opts

def smooth(x):
    a=x.clip(0.,1.)
    return a*a*(3.-2.*a)

def resolve_film(original,wet,dry,mask,mobiles,ev,shot):
    # Integrate the reflected lobe across the water footprint. No filtering of
    # the finished frame. Mesh coverage at all 8 shutters protects moving cars.
    y=lum(original).clip(.000001)
    d=lum(dry).clip(.000001)
    raw=lum(wet).clip(.000001)
    chroma=(original.max(axis=2)-original.min(axis=2))/(y+.012)
    substrate=uniform_filter(np.minimum(d,.48),size=(11,19))
    ink=smooth((d/(substrate+.0001)-1.14)/.40)
    pigment=smooth((chroma-.23)/.23)
    bare=mask*(1.-maximum_filter(mobiles,size=5))*(1.-ink)*(1.-pigment)
    bare*=1.-smooth((d*ev-.29)/.33)
    # Shallow water averages the microscopic sparkle into ribbons.
    # A horizontal specular footprint, not a blur on the painted markings.
    def integrate(a):
        return uniform_filter(uniform_filter(a,(6,23)),(5,17))
    support=integrate(bare)
    valid=smooth((support-.06)/.24)
    proxy=np.maximum(support,.0001)
    field=integrate(np.log(y+.002)*bare)/proxy
    level=np.exp(field)-.002
    signal=integrate(np.log1p(raw/(d+.009))*bare)/proxy
    pools=smooth((signal-.53)/.67)
    # Small signal residual in the binder is preserved. Rough highlights
    # on wet microfacets use a broader footprint than the undercoat.
    density=(.58+.40*pools)*valid*bare
    ratio=(level/np.maximum(.00001,y)).clip(.06,5.)
    unlit=(.57 if shot=='S1' else .81)
    gain=unlit+.085*pools
    factor=1.-density+density*ratio*gain
    return np.ascontiguousarray(original*factor[:,:,None],dtype='f4')

def scatter(film,opt,ev,look,cov,shot):
    if opt.shape[2]==9:
        from gust import develop
        return develop(film,opt,ev,look,cov,shot)
    # Two populations: broad multiple-overlap mist and the tyre contact fan.
    # Fitted effective extinction and light are optical choices only.
    mt=opt[:,:,0];ft=opt[:,:,1]
    k,fill,jet={'storm':(.76,.75,1.22),'squall':(.94,.80,1.35),'shower':(.58,.62,1.12)}[look]
    thin=opt[:,:,2];drops=opt[:,:,3];phase=opt[:,:,4]/np.maximum(mt,.0001)
    # A parcel represents many smaller droplets. Reconstruct a continuous
    # envelope in the optical field only, with no colour or geometry blur.
    # The angular footprint is largest in the foreshortened head-on shot.
    radius={'S1':10,'S2':27,'S3':12,'S4':15,'S5':17}[shot]
    def diffuse(a):
        return uniform_filter(uniform_filter(a,(radius,radius+6)),(radius+2,radius+4))
    near=diffuse(mt)
    side=diffuse(ft)
    coverage=cov[:,:,1]
    edgeguard=1.-coverage
    mix_mist=mt+(near-mt)*.63*edgeguard
    mix_fan=ft+(side-ft)*.89*edgeguard
    mist=(.955*mix_mist+.045*np.minimum(thin,2.4*mix_mist))*k
    fan=(.945*mix_fan+.055*np.minimum(drops,3.*mix_fan))*(1.45*k)
    tau=mist+fan
    trans=np.exp(-tau)
    edge=uniform_filter(tau,(27,31))
    mix=fan/np.maximum(.00001,tau)
    # A finite scattering source with lower incident irradiance in
    # the plume core. Introduce no extra particles or screen-space noise.
    # Vary incident intensity in world space and resolve the bright, fast
    # sheet at ground level separately from the quieter hanging mist.
    phase=(diffuse(opt[:,:,4])+.25*opt[:,:,4]+.03)/(near+.25*mt+.03)
    relief=np.clip((thin-mt)/(.5+mt),-.85,1.3)
    texture=np.clip((mt-near)/(.65+near),-.7,.9)
    depthlight=.66+.34*np.exp(-.44*edge)
    illumination=depthlight*(1.+1.06*(phase-1.)*(1.-mix)+.045*relief+.105*texture)
    light=(fill*(1.-mix)+jet*mix)*illumination/ev
    air=light[:,:,None]*np.array([.965,.99,1.026],dtype='f4')
    return np.ascontiguousarray(film*trans[:,:,None]+air*(1.-trans[:,:,None]),'f4')

def record_of(src):
    return {r['frame']:r for r in read(src/'return/frames.json')}
def trace_of(src):
    return {r['frame']:r for r in map(json.loads,(src/'return/render.jsonl').read_text().splitlines()) if r.get('event')=='frame'}

def surface_check(rgb):
    # Native lens output. Locate the actual diagonal marking at frame 331.
    y=lum(np.frombuffer(rgb,'u1').reshape(1080,1920,3).astype('f4'))
    x=np.arange(16,755)
    mark=np.rint(854.7+.146*x).astype(int)
    profile=y[mark[None,:]+np.arange(-4,5)[:,None],x[None,:]].max(0)
    a=y[800:900,346:772]
    dx=float(abs(np.diff(a,axis=1)).mean())
    dy=float(abs(np.diff(a,axis=0)).mean())
    # A one-pixel glint is bright with no bright neighbour on either side.
    lonely=(a[:,1:-1]>165)&(a[:,:-2]<108)&(a[:,2:]<108)
    im=np.frombuffer(rgb,'u1').reshape(1080,1920,3)
    bands={}
    for name,u,v in [('wall_red',117,323),('separator',166,323),('inner_red',211,322)]:
        bands[name]=np.median(im[v-4:v+5,u-4:u+5],axis=(0,1)).tolist()
    return dict(bands=bands,line_samples=len(x),line_min_peak=float(profile.min()),line_fraction_over_180=float((profile>=180).mean()),single_hot_pixels=int(lonely.sum()),horizontal_mean_delta=dx,vertical_mean_delta=dy,road_p10=float(np.percentile(a,10)),road_p98=float(np.percentile(a,98)),road_fraction_over_240=float((a>=240).mean()))

def stripe_check(data):
    for name in ('wall_red','inner_red'):
        r,g,b=data['bands'][name]
        assert r-max(g,b)>32,data
    assert min(data['bands']['separator'])>100,data
    assert data['line_fraction_over_180']>.985 and data['single_hot_pixels']<=2,data
    assert data['vertical_mean_delta']>2.2*data['horizontal_mean_delta'] and data['road_fraction_over_240']<.015,data
    assert data['road_p98']-data['road_p10']>55,data

def parallel_frames(ids,n,preview):
    # Feed native frames, not interpolated ones, to independent camera workers.
    import sys
    scope=[i for i in ids if opts.get('rerun') or 306<=i<492]
    assert scope and (not preview or scope==ids)
    procs=[sp.Popen([sys.executable,'-Bu',__file__],env=dict(os.environ,BH_STRIPE=str(k),BH_STRIPES=str(n))) for k in range(n)]
    prefix=[];suffix=[];segments=[f'part{k}.mp4' for k in range(n)]
    if len(scope)!=len(ids):
        prior=jobs/('bhvimage01-'+job.name.split('-')[-1])
        before=read(prior/'return/frames.json')
        assert [q['frame'] for q in before]==ids and read(prior/'return/grade.json')['sha256']==sha(prior/'section.mp4')
        def keep(start,stop,name):
            file=job/name
            trim=f'trim=start_frame={start}:end_frame={stop},setpts=PTS-STARTPTS'
            cmd=['ffmpeg','-nostdin','-v','error','-xerror','-i',prior/'section.mp4','-vf',trim]
            sp.run(cmd+['-c:v','libx264','-threads','4','-crf','0','-preset','veryfast','-g','50','-video_track_timescale','12800',file],check=True)
            def digest(command):
                return sp.check_output(command+['-an','-f','hash','-hash','sha256','-']).decode().strip()
            check=digest(cmd)
            assert digest(['ffmpeg','-nostdin','-v','error','-xerror','-i',file])==check
            print('VERIFIED retained YUV',prior.name,start,stop,check,flush=True)
            (out/'retained.json').write_text(json.dumps(dict(source=prior.name,yuv_sha256=check,frames=ids[start:stop])))
            return before[start:stop]
        if ids[0]<scope[0]:
            prefix=keep(0,ids.index(scope[0]),'pre.mp4');segments.insert(0,'pre.mp4')
        if ids[-1]>scope[-1]:
            suffix=keep(ids.index(scope[-1])+1,len(ids),'post.mp4');segments.append('post.mp4')
    codes=[p.wait() for p in procs]
    assert not any(codes),codes
    records=prefix+[r for k in range(n) for r in read(job/f'part{k}.json')]+suffix
    assert [r['frame'] for r in records]==ids
    assert len({r['rgb_sha256'] for r in records})==len(ids)
    video=out/'motion.mp4' if preview else job/'section.mp4'
    cuts=job/'parts.txt'
    cuts.write_text(''.join(f"file '{p}'\n" for p in segments))
    sp.run(['ffmpeg','-nostdin','-v','error','-xerror','-f','concat','-safe','0','-i',cuts,'-c:v','copy','-movflags','+faststart',video],check=True)
    count=sp.check_output(['ffprobe','-v','error','-select_streams','v:0','-show_entries','stream=nb_frames','-of','csv=p=0',video])
    assert int(count)==len(ids)
    (out/'frames.json').write_text(json.dumps(records,indent=1))
    if not preview:
        note='New CUDA re-advection and directional optical resolve on the original wet HDR.' if opts.get('rerun') else 'Original wet HDR and Warp optical fields.'
        (out/'grade.json').write_text(json.dumps(dict(source=opts['source'],frames=len(records),sha256=sha(video),response='rain',scattering=opts['look'],fields=opts['field'].split(','),surface=opts['surface'],method=note+' S2 only: matched linear dry base, pit-wall bands, wet incident light, projected vehicle and lamp reflections.'),indent=2))
    print('VERIFIED PARTS',n,len(ids),flush=True)

def main():
    start=time.time()
    workers={};trace={};records=[]
    with (jobs/'nybhwetfilm03/return/frames.csv').open() as f:frames=list(csv.DictReader(f))
    assert len(frames)==1061 and all(r['response']=='rain' for r in frames)
    sources=opts['field'].split(',')
    paths={}
    for s in sources:
        base=jobs/s
        assert read(base/'result.json')['ok']
        for r in read(base/'return/optical.json')['frames']:
            paths[r['frame']]=(base,r)
    preview=opts.get('preview',False)
    if preview:
        which=opts.get('frames','')
        ids=sorted(paths) if not which else sorted(set(i for group in which.split(',') for i in range(int(group.split(':')[0]),int(group.split(':')[-1])+1)))
    else:
        source=jobs/opts['source']
        ids=read(source/'options.json')['frames']
        assert read(source/'result.json')['ok']
    assert all(i in paths for i in ids)
    look=opts.get('look','storm')
    part=os.environ.get('BH_STRIPE')
    if opts.get('surface') and len(ids)>15:
        if part is None:return parallel_frames(ids,min(7,max(3,len(ids)//7)),preview)
        ids=list(map(int,np.array_split([i for i in ids if opts.get('rerun') or 306<=i<492],int(os.environ['BH_STRIPES']))[int(part)]))
    with tempfile.TemporaryDirectory() as tmp:
        exe=compile_sensor(tmp)
        enc=None
        if not preview or len(ids)>15 or part is not None:
            video=job/'section.mp4' if not preview else out/'motion.mp4'
            if part is not None:video=job/f'part{part}.mp4'
            enc=sp.Popen(['ffmpeg','-v','error','-nostdin','-xerror','-f','rawvideo','-pix_fmt','rgb24','-s','1920x1080','-framerate','50','-i','pipe:0','-an','-vf','scale=in_range=full:out_range=tv:out_color_matrix=bt709:flags=accurate_rnd+full_chroma_int,format=yuv420p','-c:v','libx264','-colorspace','bt709','-color_primaries','bt709','-color_trc','bt709','-threads','6','-crf','14' if preview else '0','-preset','veryfast','-g','50','-video_track_timescale','12800',video],stdin=sp.PIPE)
        def sensor(hdr,i,ev):
            return sp.check_output([exe,'expose',str(i),str(ev)],input=hdr.tobytes())
        def still(rgb,key):
            Image.frombytes('RGB',(1920,1080),rgb).save(out/(key+'.jpg'),quality=98,subsampling=0)
        for j,i in enumerate(ids):
            row=frames[i];w=row['worker']
            if w not in workers:
                workers[w]=record_of(jobs/w);trace[w]=trace_of(jobs/w)
            prev=workers[w][i]
            base,field=paths[i];path=base/'fields'/f'{i:06d}.npz'
            assert sha(path)==field['sha256']
            with np.load(path,allow_pickle=False) as a:
                op=a['optical'].astype('f4')
                cov=a['coverage'].astype('f4')*.125
            ref=jobs/row['reference_worker']/'evidence'/f'{i:06d}.npy'
            raw=jobs/row['radiance_file']
            assert sha(ref)==row['reference_hdr_sha256'] and sha(raw)==row['hdr_sha256']==prev['hdr_sha256']
            dry=np.load(ref,allow_pickle=False);wet=np.load(raw,allow_pickle=False)
            ev=frames_for(i,1920,32,False)[-1]
            assert float(row['exposure'])==ev
            pre=expose(wet,dry,ev,'rain')
            if opts.get('surface')=='measure' and row['shot']=='S2':
                k=i//48*48
                with np.load(jobs/'bhvscene03'/f'pose{k:04d}.npz',allow_pickle=False) as a:
                    view=a['views'][8*(i-k):8*(i-k+1)].mean(0)
                    anchor=a['anchor'][i-k]
                    vis=a['vis'][i-k]
                from scipy.ndimage import label,find_objects
                labels,num=label(cov[:,:,1]>.45)
                boxes=[[s[1].start,s[0].start,s[1].stop,s[0].stop] for s in find_objects(labels) if s[1].stop-s[1].start>30]
                probes={}
                for y in (450,600,720,800,850,880,930,960,1010,1050):
                    probes[y]=[[round(float(np.median(lum(b)[y-2:y+3,x-10:x+10]*ev)),5) for b in (dry,wet,pre)] for x in [230,480,640,810,1100,1290,1500]]
                (out/f'probe{i}.json').write_text(json.dumps(dict(boxes=boxes,view=view.tolist(),anchor=anchor.tolist(),vis=vis.tolist(),ev=ev,probes=probes)))
                Image.fromarray(np.uint8(np.stack([cov[:,:,1],cov[:,:,0],cov[:,:,0]*0],axis=-1)*255)).save(out/f'mask{i}.png')
                still(sensor(pre,i,ev),f'raw-{i}')
                if i==331:
                    still(sensor(dry,i,ev),'dry331')
                    still(sensor(wet,i,ev),'wet331')
            rec=dict(prev,reference_worker=row['reference_worker'],reference_hdr_sha256=row['reference_hdr_sha256'],response='rain',radiance_file=row['radiance_file'],original_rgb_sha256=prev['rgb_sha256'],response_worker=job.name,airfield=base.name,airfield_sha256=field['sha256'],scattering=look)
            if row['shot']=='S2' and opts.get('surface') not in (None,'measure'):
                from surface import shade
                film=shade(jobs,i,pre,wet,dry,cov,ev,opts['surface'])
                rec.update(surface=opts['surface'],fixtures='bhvlight01',surface_sha256=sha(Path(__file__).with_name('surface.py')))
            else:
                film=resolve_film(pre,wet,dry,cov[:,:,0],cov[:,:,1],ev,row['shot'])
            lamp=idx[i]['lamp_worker']
            if lamp:
                if lamp not in lamps:lamps[lamp]=load_manifest(jobs/lamp)
                combine(jobs/lamp,lamps[lamp],film,i,rec,trace[w][i]['samples'])
            if i==331:
                crop=np.s_[800:900,346:772]
                rec['road_test']=dict(max_mist_tau=float(op[crop][:,:,0].max()),max_fan_tau=float(op[crop][:,:,1].max()),road_fraction=float(cov[crop][:,:,0].mean()))
                for label,hdr in [('old',pre),('film',film)]:
                    rgb=sensor(hdr,i,ev)
                    y=lum(np.frombuffer(rgb,'u1').reshape(1080,1920,3)[crop].astype('f4'))
                    rec['road_test'][label+'_luma']=float(y.mean())
                    rec['road_test'][label+'_variation']=float(np.std(y-gaussian_filter(y,5.)))
                    if preview:still(rgb,label+'-0331')
                print('ROAD',rec['road_test'],flush=True)
            if preview and i in [331,390,751] and not enc and not opts.get('surface'):
                for label in ['shower','squall']:
                    still(sensor(scatter(film,op,ev,label,cov,row['shot']),i,ev),label+f'-{i:04d}')
            rgb=sensor(scatter(film,op,ev,look,cov,row['shot']),i,ev)
            if opts.get('rerun'):
                assert op.shape[2]==9
                rec.update(gust_sha256=sha(Path(__file__).with_name('gust.py')),fresh_optical_peak=float(op[:,:,5].max()),streak_optical_peak=float(op[:,:,8].max()))
            im=np.frombuffer(rgb,'u1').reshape(1080,1920,3)
            if i==331 and rec.get('surface'):
                rec['surface_check']=surface_check(rgb)
                print('MARKING',rec['surface_check'],flush=True)
                if not preview:stripe_check(rec['surface_check'])
            y=lum(im.astype('f4'))
            rec.update(rgb_sha256=hashlib.sha256(rgb).hexdigest(),mean_luma=float(y.mean()),mean_rgb=im[::8,::8].mean(axis=(0,1)).tolist(),highlights_fraction=float((y>=240).mean()),p95_luma=float(np.percentile(y[::4,::4],95)))
            if i==390:
                rec.update(lower_avg=float(y[885:1045,700:845].mean()),upper_avg=float(y[40:370,620:940].mean()),lower_fraction_ge240=float((y[885:1045,700:845]>=240).mean()))
                film_luma=lum(np.frombuffer(sensor(film,i,ev),'u1').reshape(1080,1920,3)[40:370,620:940].astype('f4'))
                rec['upper_surface_only']=float(film_luma.mean())
                rec['upper_mist_optical_depth']=float(op[40:370,620:940,0].mean())
            if enc:enc.stdin.write(rgb)
            if (preview and not enc) or i in [230,331,390,430,477,610,751,1000]:
                still(rgb,look+f'-{i:04d}')
            records.append(rec)
            if j%16==0:print('CAMERA',i,round(time.time()-start,2),rec['mean_luma'],flush=True)
        if enc:
            enc.stdin.close();assert enc.wait()==0
        assert len(set(r['rgb_sha256'] for r in records))==len(ids)
        if part is not None:
            (job/f'part{part}.json').write_text(json.dumps(records))
            return
        (out/'frames.json').write_text(json.dumps(records,indent=1))
        if not preview:
            (out/'grade.json').write_text(json.dumps(dict(source=source.name,frames=len(records),sha256=sha(video),response='rain',scattering=look,fields=sources,method='Original wet HDR, resolved film reflection, volume from original Warp parcel caches and wet vehicle occlusion, original lens. No change to driving or water quantities.'),indent=2))
        print('VERIFIED',len(ids),round(time.time()-start,2),flush=True)
if __name__=='__main__':main()
