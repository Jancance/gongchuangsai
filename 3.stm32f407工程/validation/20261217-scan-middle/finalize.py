from pathlib import Path
import hashlib,json,subprocess,shutil,difflib
out=Path(__file__).resolve().parent;root=out.parents[1]
manifest=json.loads((out/'source_manifest.json').read_text('utf-8'))
sha=lambda b:hashlib.sha256(b).hexdigest()
for name,entry in manifest.items():
 data=(root/name).read_bytes()
 if 'before' in entry:
  before=(out/'before'/name).read_bytes()
  entry.update(after=sha(data),crlf_after=data.count(b'\r\n'),bare_lf_after=data.count(b'\n')-data.count(b'\r\n'))
  assert entry['before']==sha(before)
  assert entry['bare_lf_before']==entry['bare_lf_after']
 else:assert sha(data)==entry['preserved'],name
(out/'source_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n','utf-8')
stage=(root/'CHASSIS/USER/stage3_cycle.inc').read_bytes();old=(out/'before/CHASSIS/USER/stage3_cycle.inc').read_bytes()
marker=b'  /* Recover only after the three placement operations complete. */'
assert stage[stage.index(marker):]==old[old.index(marker):]
it=(root/'CHASSIS/USER/integration10_complete.inc').read_bytes()
oldit=(out/'before/CHASSIS/USER/integration10_complete.inc').read_bytes()
assert it==oldit.replace(b'g_it_extension_mm!=0.0f || g_it_dm_deg!=s3_yaw[s3_positions[g_stage3_item]-1U] ||',b'g_it_extension_mm!=0.0f || g_it_dm_deg!=s3_place_yaw[s3_positions[g_stage3_item]-1U] ||').replace(b'it_stage3_place.goal.extension_mm=s3_x[ring];',b'it_stage3_place.goal.extension_mm=s3_place_x[ring];')
changed=[name for name,entry in manifest.items() if 'before' in entry]
result=subprocess.run(['git','-c','core.whitespace=blank-at-eol,blank-at-eof,space-before-tab,cr-at-eol','diff','--check','--',*[str(root/name) for name in changed]],cwd=root,capture_output=True)
(out/'diff-check.log').write_bytes(result.stdout+result.stderr);assert result.returncode==0
result=subprocess.run(['git','diff','--',*[str(root/name) for name in changed]],cwd=root,capture_output=True)
(out/'source.diff').write_bytes(result.stdout)
images=out/'image';images.mkdir(exist_ok=True)
axf=root/'Objects/Vehicle_Integrated/Vehicle_Integrated.axf'
shutil.copyfile(axf,images/'Vehicle_Integrated.axf')
arm=Path(r'D:\Keil_v5\ARM\arm5_compiler\Bin')
for flag,filename in [('--bin','Vehicle_Integrated.bin'),('--i32combined','Vehicle_Integrated.hex')]:
 subprocess.run([str(arm/'fromelf.exe'),flag,'--output',str(images/filename),str(axf)],check=True)
hashes={p.name:{'sha256':sha(p.read_bytes()),'bytes':p.stat().st_size} for p in images.iterdir()}
(out/'image_manifest.json').write_text(json.dumps(hashes,indent=2)+'\n','utf-8')
(out/'audit.json').write_text(json.dumps({'project_preexisting_edits_preserved':True,'recovery_phase_17_onward_byte_identical':True,'integration_changes_only_two_placement_references':True,'bare_lf_counts_preserved':True,'diff_check_pass':True,'hardware_accessed':False,'git_commit_or_push':False,'modified_source_files':changed},indent=2)+'\n','utf-8')
print(json.dumps(hashes,indent=2))
