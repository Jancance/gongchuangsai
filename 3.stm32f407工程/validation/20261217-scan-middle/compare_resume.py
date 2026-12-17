from pathlib import Path
import subprocess,sys,shutil,json
out=Path(__file__).resolve().parent;root=out.parents[1];p=root/'CHASSIS/USER/zone2_nav_path.c'
d=p.read_bytes();start=d.index(b'    if(!startup && first.x_mm!=scan.x_mm) {');end=d.index(b'    /* Retain the staging node:',start)
try:
 p.write_bytes(d[:start]+d[end:])
 subprocess.run([sys.executable,str(out/'arm/run.py'),str(root)],capture_output=True)
 shutil.copyfile(out/'arm/result.json',out/'baseline-resume.json')
finally:p.write_bytes(d)
data=json.loads((out/'baseline-resume.json').read_text('utf-8'))
print(json.dumps({k:data[k] for k in ['resume_metrics','resume_stops','failure_lines']}))
