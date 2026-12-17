"""Manual rollback of this task's five source files; preserves project settings.
Run only when reverting this candidate is intended, then rebuild in Keil.
"""
from pathlib import Path
import hashlib,json
out=Path(__file__).resolve().parent;root=out.parents[1]
manifest=json.loads((out/'source_manifest.json').read_text('utf-8'))
files=[name for name,entry in manifest.items() if 'before' in entry]
for name in files:
 assert hashlib.sha256((root/name).read_bytes()).hexdigest()==manifest[name]['after'],f'Later changes detected, refusing rollback: {name}'
for name in files:(root/name).write_bytes((out/'before'/name).read_bytes())
print('Restored only five source files. Rebuild Vehicle_Integrated; old build artifacts are not restored.')
