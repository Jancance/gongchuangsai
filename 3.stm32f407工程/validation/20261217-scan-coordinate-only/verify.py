from pathlib import Path
import difflib, hashlib, json, subprocess
out = Path(__file__).resolve().parent
root = out.parents[1]
prior = root / 'validation/20261217-scan-middle'
manifest = json.loads((prior / 'source_manifest.json').read_text('utf-8'))
sha = lambda b: hashlib.sha256(b).hexdigest()
audit, diff = {}, []
for name, entry in manifest.items():
    data = (root/name).read_bytes()
    before = (prior/'before'/name).read_bytes()
    if name.endswith('zone2_nav_path.c'):
        expected = before
    elif name.endswith('zone2_nav_path.h'):
        expected = before.replace(b'#define ZONE2_QR_Y_MM 300.0f', b'#define ZONE2_QR_Y_MM 350.0f')
    elif name.endswith('vehicle_tuning.h'):
        expected = before
        for old,new in [(b'15cm',b'20cm'),(b'150mm',b'200mm'),(b'(1200,300)',b'(1200,350)'),(b'VEHICLE_STAGE1_FORWARD_CM 15.0f',b'VEHICLE_STAGE1_FORWARD_CM 20.0f'),(b'Y=300',b'Y=350'),(b'158.5mm',b'208.5mm')]:
            expected = expected.replace(old,new)
    else:
        assert sha(data) == entry.get('after',entry.get('preserved')), name
        expected = data
    assert data == expected, name
    audit[name] = {'original_baseline_sha256':sha(before),'previous_candidate_sha256':entry.get('after',entry.get('preserved')),'current_sha256':sha(data),'assertion_passed':True}
    if name.endswith(('vehicle_tuning.h','zone2_nav_path.h','zone2_nav_path.c')):
        diff.extend(difflib.unified_diff(before.decode('gbk',errors='replace').splitlines(True), data.decode('gbk',errors='replace').splitlines(True),fromfile='before/'+name,tofile='current/'+name))
(out/'baseline-navigation.diff').write_text(''.join(diff),'utf-8')
(out/'audit.json').write_text(json.dumps(audit,indent=2)+'\n','utf-8')
result=subprocess.run(['git','-c','core.quotepath=false','status','--short','-uno'],cwd=root,capture_output=True,check=True)
(out/'status-after.txt').write_bytes(result.stdout)
print(json.dumps(audit,indent=2))
