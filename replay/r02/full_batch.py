"""Render a checked contiguous packet. Keep motion and delivered pixels on the shared volume."""
from pathlib import Path
import os,sys,subprocess as sp,hashlib,json,shutil,tempfile,time
import numpy as np
from PIL import Image
from lens_checkpoint import checked_cover
def read(p):return json.loads(p.read_text())
def dispatch(job,opts,code):
    jobs=job.parent;out=job/'return';frames=opts['frames'];cache=jobs/opts['cache']
    assert frames==list(range(frames[0],frames[-1]+1))
    assert read(cache/'result.json')['ok']
    assert read(jobs/'bhqdryfinish02/result.json')['ok']
    world=read(cache/'return/world.json')
    assert world['scene']==opts['base'] and world['device']['is_cuda'] and world['hz']==240
    fi={s['frame']:s for s in world['frames']};assert all(f in fi for f in frames)
    proof=jobs/opts['pilot'];assert read(proof/'result.json')['ok']
    assert read(proof/'options.json')['deck']==opts['deck']
    test=read(proof/'return/native.json')
    expected_cover=checked_cover(jobs,opts,test,code)
    assert test['view']==world['view'] and test['frames']
    settings=dict(test['params'])
    for key in tuple(settings):
        if settings[key] is None:del settings[key]
    assert settings.get('droplet_fraction',0)>0 and settings['albedo']>0
    assert bool(settings.get('cover'))==(world['view']=='ride')
    settings.update(full=True,frames=frames,cache=cache.name,base=world['scene'])
    (job/'author.json').write_text(json.dumps(settings))
    print('STAGE START',world['view'],frames[0],frames[-1],'validated',proof.name,flush=True)
    packet=job/'packet'
    if opts.get('clip_gate'):
        gate=jobs/opts['clip_gate']
        assert read(gate/'result.json')['ok']
        checks=read(gate/'return/preflight.json')
        assert checks['checked']==264 and checks['shutter_pairs']==2112
        for n in frames:
            assert checks['water'][cache.name][str(n)]==fi[n]['sha256']
    else:
        assert read(jobs/'bhxready24/return/preflight.json')['shutter_pairs']==12000
    with tempfile.TemporaryDirectory(dir='/tmp') as tmp:
        d=Path(tmp);env=dict(os.environ,BH_STAGE_JOB=json.dumps(settings),BH_PACKET=str(packet),BH_NATIVE_STAGE=tmp)
        assert 'facets' not in settings and 'packet_response' not in settings
        author='parcel_skin' if settings.get('skins') else 'native_stage'
        sp.run(['/env/usd/bin/python','-Bu','replay/r02/'+author+'.py'],env=env,check=True)
        report=read(d/'stage.json')
        assert report['facet_code']==code['replay/r02/water_volume.py']
        assert [s['frame'] for s in report['frames']]==frames
        assert all(('cover' in q)==(world['view']=='ride') for f in report['frames'] for q in f['shutter'])
        assert all([s['source']==fi[s['frame']] for s in report['frames']])
        assert report['parameters']==test['params']
        shutil.copyfile(d/'stage.json',job/'stage.json')
        if 'cover' in report:
            assert world['view']=='ride' and report['cover']==expected_cover
            shutil.copyfile(d/'CoverWater.mdl',job/'CoverWater.mdl')
        if 'skins' in settings:
            source=jobs/test['stage'];previous=read(source/'return/stage.json')
            assert previous['surface_code']==report['surface_code']==hashlib.sha256(Path('replay/r02/parcel_skin.py').read_bytes()).hexdigest()
            assert previous['surface_mdl']==report['surface_mdl']==hashlib.sha256((d/'WaterParcel.mdl').read_bytes()).hexdigest()
            assert all(q['surfaces']['live']>0 for f in report['frames'] for q in f['shutter'])
            shutil.copyfile(d/'WaterParcel.mdl',job/'WaterParcel.mdl')
        tree=(d/'all.usda').read_text()
        assert '/work/jobs/'+world['scene']+'/wet.usda' in tree
        (job/'all.usda').write_text(tree.replace('/work/jobs/','../'))
        # Intermediate USD samples can be rebuilt from persistent world-space
        # inputs and author.json. Do not retain a second, hundred-GB animation.
        sp.run([sys.executable,'-Bu','replay/r02/full_trace.py'],env=env,check=True)
        # Keep representative editable shutter layers for each camera. The
        # remaining baked layers are regenerated from their immutable samples.
        if opts.get('inspect') or set([0,331,590,947,1000,1061,1279,1499]).intersection(s['source']['output'] for s in report['frames']):
            shutil.copyfile(d/'water.usdc',job/'water.usdc')
    data=read(packet/'native.json')
    assert data['code']==code and data['params']==test['params'] and data['stage_sha256']==report['usd_sha256']
    assert [s['frame'] for s in data['frames']]==frames
    for r in data['frames']:
        assert r['output']==fi[r['frame']]['output']
        path=packet/'sensor'/('%06d.png'%r['output'])
        with Image.open(path) as im:
            assert im.size==(1920,1080) and hashlib.sha256(im.tobytes()).hexdigest()==r['rgb_sha256']
            if opts.get('inspect'):
                im.save(out/('frame-%04d.jpg'%r['source']),quality=98,subsampling=0)
        assert r['white']<.48 and 14.<r['mean']<241.,r['output']
    for key in ('render.jsonl','render-product.usda','native.json','diagnostics.txt'):
        shutil.copyfile(packet/key,out/key)
    # The receipt keeps the product exactly as rendered; a separate recipe is
    # anchored at job/ instead of referring to a temporary authoring directory.
    import re
    recipe,count=re.subn(r'subLayers = \[@[^@]+/all.usda@\]','subLayers = [@./all.usda@]',(out/'render-product.usda').read_text())
    assert count==1
    (job/'recipe.usda').write_text(recipe)
    if opts.get('inspect'):
        shutil.copyfile(job/'stage.json',out/'stage.json')
        shutil.copyfile(job/'recipe.usda',out/'recipe.usda')
        shutil.copyfile(job/'all.usda',out/'all.usda')
        if (job/'CoverWater.mdl').is_file():shutil.copyfile(job/'CoverWater.mdl',out/'CoverWater.mdl')
        if (job/'WaterParcel.mdl').is_file():shutil.copyfile(job/'WaterParcel.mdl',out/'WaterParcel.mdl')
    for p in packet.glob('wet-*.jpg'):shutil.copyfile(p,out/p.name)
    print('VERIFIED PACKET',job.name,len(frames),data['frames'][0]['output'],data['frames'][-1]['output'],flush=True)
