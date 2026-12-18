from pathlib import Path
import hashlib,subprocess
base=Path('/home/lw/slam-research');r=base/'results/diagnosis/corridor01-observation-range50-target-20261108-001'
assert not (r/'checks/actions.log').exists(),'Cannot revise a used experiment'
p=r/'run.sh';s=p.read_text();assert s.count('\n+   -v ')==1
p.write_text(s.replace('\n+   -v ','\n   -v '))
# Update ONLY the known unused launch-script hash; preserve all other identities.
f=r/'config/frozen.sha256';lines=f.read_text().splitlines();old=[l for l in lines if l.endswith('  '+str(p))];assert len(old)==1
lines[lines.index(old[0])]=hashlib.sha256(p.read_bytes()).hexdigest()+'  '+str(p);f.write_text('\n'.join(lines)+'\n')
subprocess.run(['bash','-n',str(p)],check=True)
assert not any(l.startswith('+') for l in p.read_text().splitlines())
print('Unused launch script finalized; no runtime actions')
