"""Read-only hash audit of the two protected source projects and local dependencies."""
from pathlib import Path
import csv,hashlib,json,os,xml.etree.ElementTree as ET
root=Path(__file__).resolve().parents[1]
baseline=Path(os.environ['TEMP'])/'pre_hash_9731cbdb7f20.csv'
rows=list(csv.DictReader(baseline.open(encoding='utf-8-sig')))
changed=[];missing=[];known={}
for row in rows:
 p=Path(row['Root'])/row['Path'];known[str(p).lower()]=True
 if not p.is_file():missing.append(str(p));continue
 digest=hashlib.sha256(p.read_bytes()).hexdigest().upper()
 if digest!=row['Sha256'].upper():changed.append(str(p))
added=[]
for base in {row['Root'] for row in rows}:
 for p in Path(base).rglob('*'):
  if p.is_file() and str(p).lower() not in known:added.append(str(p))
tree=ET.parse(root/'sanjie-teach-f407.uvprojx')
bad=[]
for tag in ('FilePath','IncludePath'):
 for e in tree.iter(tag):
  for entry in (e.text or '').split(';'):
   if not entry.strip():continue
   p=(root/entry.replace('\\','/')).resolve()
   if not p.is_relative_to(root) or not p.exists():bad.append(str(p))
dependencies=[]
for p in (root/'Objects').rglob('*.d'):
 text=p.read_text(encoding='latin1')
 for line in text.splitlines():
  if ': ' not in line:continue
  dep=line.split(': ',1)[1].strip().replace('\\','/')
  path=Path(dep) if ':' in dep else root/dep
  path=path.resolve()
  if not path.is_relative_to(root) and 'keil' not in str(path).lower():dependencies.append(str(path))
report=dict(baseline=str(baseline),protected_files=len(rows),changed=changed,missing=missing,added=added,
            invalid_project_paths=bad,external_non_toolchain_dependencies=sorted(set(dependencies)),
            hardware_used=False)
dest=root/'verification'/'isolation-results.json'
dest.write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
print(json.dumps(report,ensure_ascii=False,indent=2))
assert len(rows)==3830 and not changed and not missing and not added and not bad and not dependencies
