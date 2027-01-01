"""Collect the dry-run physics handoff and configuration, never renderer binaries."""
import hashlib, json, os, zipfile
from pathlib import Path
job=Path(os.environ['BH_JOB'])
jobs=job.parent
out=job/'return'
master=json.loads((jobs/'ogstraightvaluesmaster03/return/master.json').read_text())
tasks=('physfit02 linksrace01 wheelcheck01 warprace01 carmodel01 carrig01 carverify01 trackcapture01 trackusd01 '
       'ads02 traffic01 motionstage01 ogstraightprod01 ogstraightvalues03 ogstraightvalues04 ogstraightvalues05 '
       'ogstraightvalues06 ogstraightvalues07 ogstraightvalues09 ogstraightvaluesmaster03 raceonly01 raceonboard01 '
       'ogdash02 ogimpact01 depth31a warpdemofill01 masterwarp01 lampfaces01 lampgate01 valuesunit01 '
       'masterlive01a masterlive01c masterlivefast01-0 masterlivefast01-1 masterlivefast01-2 masterride01-0 '
       'masterride01-1 masterridefast01-0 masterridefast01-1 lampopening01 lamprushlive00 lamprushlive01 '
       'lamprushlive02 lamprushride00 lamprushride01 lamprushride02 lamponsplit00 lamponsplit01 lamponsplit02 '
       'valueslive06-0 valueslive06-1 valueslive06-2 valueslive06-3 valueslive04-2 valueslive04-3 '
       'bhpairridea01 bhpairrideb01').split()
members={}
with zipfile.ZipFile(out/'production-inputs.zip','w',zipfile.ZIP_DEFLATED,compresslevel=4) as z:
    def capture(p):
        assert p.is_file() and not p.is_symlink()
        name=p.relative_to(jobs.parent).as_posix()
        if name not in members:
            data=p.read_bytes()
            members[name]=dict(size=len(data),sha256=hashlib.sha256(data).hexdigest())
            z.writestr(name,data)
        return members[name]['sha256']
    for key,file in [('physics','physfit02/race.npz'),('links','linksrace01/race_links.npz')]:
        assert capture(jobs/file)==master['physics'][key]
    for name in tasks:
        p=jobs/name
        if not (p/'options.json').is_file(): continue
        capture(p/'options.json')
        for suffix in ['probe.json','sim-versions.txt','joint-versions.txt','usd-versions.txt','rtx-versions.txt']:
            f=p/'return'/suffix
            if f.is_file():capture(f)
    for suffix in ('physfit02/return/race.json','linksrace01/return/newton_race.json','wheelcheck01/return/contacts.json',
                   'warprace01/return/contacts.json','motionstage01/return/composition.json',
                   'raceonly01/return/edit.csv','raceonboard01/return/onboard.csv','ogdash02/return/readings.csv',
                   'ogstraightvaluesmaster03/return/master.json','ogstraightvalues03/return/conversion.json',
                   'ogstraightvalues07/Coating.mdl','ogstraightvalues09/return/contact.json','lampgate01/return/frustum.json',
                   'lampfaces01/return/faces.json','masterwarp01/return/depth.json'):
        f=jobs/suffix
        if f.is_file():capture(f)
    # Small, authored shot roots only. These reference a larger USD volume.
    for filename in ('ogstraightvaluesmaster03/master.usdc','raceonboard01/onboard.usda','lampfaces01/live.usdc','lampfaces01/ride.usdc'):
        f=jobs/filename
        if f.is_file() and f.stat().st_size<25_000_000:capture(f)
    z.writestr('inventory.json',json.dumps(members,indent=2))
print('Cache and run configuration',len(members),sum(t['size'] for t in members.values()),(out/'production-inputs.zip').stat().st_size,flush=True)
