"""Verify the unchanged reference scene for an off-gate projection repair.

The first pilot and the second authoring pass remain separate records.
No replacement of a code ID, cached simulation, or pilot RGB is allowed.
"""
import hashlib,json
from pathlib import Path

PATH='replay/r02/cover_optics.py'
BEFORE='85411358cc51c867270cb7a11f32170fb85af7815741941f21f3de78e5a96610'
AFTER='7119d721892c478fef79225d19b9cc7eabe21d6e4cb32e671d4d73ce1bf9664d'
REFERENCE='bhxlayer30-lens'
RECHECK='bhxlayer39-lens'
PILOT='bhxlook30-lens'

def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()

def compare(pilot,first,again,code):
    assert pilot['stage']==REFERENCE and pilot['view']=='ride'
    assert [f['source'] for f in pilot['frames']]==[1115]
    assert [f['frame'] for f in first['frames']]==[1]
    assert first['usd_sha256']==again['usd_sha256']==pilot['stage_sha256']
    assert first['parameters']==again['parameters']==pilot['params']
    assert first['cover']==pilot['cover']
    assert first['cover']['script']==pilot['code'][PATH]==BEFORE
    assert again['cover']['script']==code[PATH]==AFTER
    assert set(code)==set(pilot['code'])
    assert {k for k,v in code.items() if pilot['code'][k]!=v}=={PATH}
    # Compare all authoring data except the elapsed time and actual script ID.
    assert set(first)==set(again) and set(first['cover'])==set(again['cover'])
    assert all(first[k]==again[k] for k in first if k not in ('author_s','cover'))
    assert all(first['cover'][k]==again['cover'][k] for k in first['cover'] if k!='script')
    return again['cover']

def checked_cover(jobs,options,pilot,code):
    if 'lens_recheck' not in options:
        assert code==pilot['code'],[k for k in code if pilot['code'].get(k)!=code[k]]
        return pilot.get('cover')
    assert options['lens_recheck']==RECHECK and options['pilot']==PILOT
    assert options['base']=='bhxbase21-ride' and options['cache']=='bhxwater21-3'
    assert all(47<=n<=74 or 89<=n<=117 for n in options['frames'])
    assert sha(Path(__file__).with_name('cover_optics.py'))==AFTER
    def load(name):
        p=jobs/name
        assert json.loads((p/'result.json').read_text())['ok']
        info=json.loads((p/'return/stage.json').read_text())
        assert sha(p/'water.usdc')==info['usd_sha256']
        assert sha(p/'CoverWater.mdl')==info['cover']['mdl']
        return info
    assert (jobs/REFERENCE/'all.usda').read_bytes()==(jobs/RECHECK/'all.usda').read_bytes()
    return compare(pilot,load(REFERENCE),load(RECHECK),code)
