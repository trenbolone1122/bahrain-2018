"""Resolve the named production partitions. Print only; no remote calls."""
import json,sys
base=['masterlive01a','masterlive01c','masterlivefast01-0','masterlivefast01-1',
      'masterlivefast01-2','masterride01-0','masterride01-1','masterridefast01-0','masterridefast01-1']
lamps=['lampopening01','lamprushlive02','lamprushlive00','lamprushlive01',
       'lamprushride00','lamprushride01','lamprushride02','lamponsplit00','lamponsplit01','lamponsplit02']
parts=[f'racepart01-{n:02d}' for n in range(22)]
parts[3]='racepart04-03'
parts[18]='racepart02-18'
parts[19]='racepart03-19'
prefixes={'masterlive01a':367,'masterride01-0':189}
lamp_prefixes={'lamprushride01':242}
plan=dict(base_workers=base,lamp_workers=lamps,parts=parts,prefixes=prefixes,
          lamp_prefixes=lamp_prefixes,checkpoints={**prefixes,**lamp_prefixes},retry_sections=True)
dependencies=base+lamps+['masterwarp01','lampcut180','lampproof01']+parts
if __name__=='__main__':
    print(','.join(dependencies) if '--after' in sys.argv else json.dumps(plan,separators=(',',':')))
