from pathlib import Path
import hashlib,json
root=Path(__file__).resolve().parents[1]
old=root.parent/'粗加工区'
extensions={'.c','.h','.s','.inc','.uvprojx'}
files=[];diff=[]
for p in root.rglob('*'):
 if not p.is_file() or p.suffix.lower() not in extensions or 'verification' in p.relative_to(root).parts:continue
 rel=p.relative_to(root);b=p.read_bytes();h=hashlib.sha256(b).hexdigest()
 files.append(dict(path=str(rel),bytes=len(b),sha256=h,crlf=b.count(b'\r\n'),bare_lf=b.count(b'\n')-b.count(b'\r\n')))
 q=old/rel
 if not q.exists() or q.read_bytes()!=b:diff.append(str(rel))
artifacts=[]
for target in ('Vehicle_Integrated','Vehicle_Offline'):
 for suffix in ('axf','hex'):
  p=root/'Objects'/target/(target+'.'+suffix)
  if p.exists():artifacts.append(dict(path=str(p.relative_to(root)),bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
report=dict(version='ST3-20261217.1',model='gpt-6.1-sol',effort='medium',
 firmware_record='0x03121701',hardware_used=False,flashed=False,pushed=False,
 source_files=files,changed_or_new_relative_to_old_rough=diff,artifacts=artifacts)
(root/'verification'/'manifest.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
print(json.dumps(dict(source_count=len(files),changed_or_new=diff,artifacts=artifacts),ensure_ascii=False,indent=2))
