"""Static source-macro matrix; no compilation, build, or hardware access."""
from pathlib import Path
import hashlib
import json
import re
import subprocess

REPO = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent

def text(path):
    raw=(REPO/path).read_bytes()
    for encoding in ("utf-8","cp936"):
        try:return raw.decode(encoding)
        except UnicodeDecodeError:pass
    raise UnicodeError(path)
def macro(src, name, default=None):
    match = re.search(r"^#define\s+" + re.escape(name) + r"\s+([^\r\n]+)", src, re.M)
    if not match:
        if default is not None: return default
        raise ValueError(name)
    return match.group(1).split("/*", 1)[0].strip()
def sha(path): return hashlib.sha256((REPO/path).read_bytes()).hexdigest()

vp_path="3.stm32f407工程/USER/vehicle_parameters.h"
vt_path="3.stm32f407工程/CHASSIS/USER/vehicle_tuning.h"
ac_path="3.stm32f407工程/CHASSIS/USER/app_config.h"
rc_path="3.stm32f407工程/CHASSIS/USER/route_config.h"
ec_path="3.stm32f407工程/CHASSIS/USER/app_entry_config.h"
vp,vt,ac,rc,ec=map(text,(vp_path,vt_path,ac_path,rc_path,ec_path))
head_vp=subprocess.check_output(["git","show","HEAD:"+vp_path],cwd=REPO).decode("utf-8")
head_ac=subprocess.check_output(["git","show","HEAD:"+ac_path],cwd=REPO).decode("cp936")
head_mode=macro(head_vp,"VEHICLE_FIELD_MODE")
current_mode=macro(vp,"VEHICLE_FIELD_MODE")
head_turn_macro=macro(head_ac,"APP_TURN_BRAKE_TRIAL_ACTIVE")
current_turn_macro=macro(ac,"APP_TURN_BRAKE_TRIAL_ACTIVE")
assert head_mode==current_mode=="VEHICLE_FIELD_MODE_NO_RADAR"
assert head_turn_macro==current_turn_macro
stage_default=int(macro(vt,"VEHICLE_STAGE1_ENABLE").removesuffix("U"))
common={"debug_entry":1,"debug_mode":3,"test_mode":3,"route_use_custom":int(macro(rc,"APP_ROUTE_USE_CUSTOM")),
        "baseline40_enable":int(macro(ac,"APP_BASELINE40_ENABLE","0U").removesuffix("U")),
        "turn90_enable":int(macro(ac,"APP_TURN90_90_ENABLE","0U").removesuffix("U")),
        "turn_brake_trial_enable":int(macro(ac,"APP_TURN_BRAKE_TRIAL_ENABLE","1U").removesuffix("U")),
        "perimeter_gate_source":macro(ac,"APP_PERIMETER_TRIAL_ACTIVE"),
        "turn90_max_rpm":int(macro(ac,"APP_TURN_BRAKE_TRIAL_DPS","30U").removesuffix("U").removesuffix("f"))==90}

def evaluate(field,tune,integrated,stage1):
    debug=common["debug_entry"]
    baseline=bool(common["baseline40_enable"] and debug and common["test_mode"]==3)
    active=bool(tune and field==3 and debug and common["test_mode"]==3 and not integrated and not stage1)
    turn90=bool((common["turn90_enable"] and baseline) or active)
    brake=bool(common["turn_brake_trial_enable"] and common["route_use_custom"] and debug and common["test_mode"]==3)
    return {"field_mode":field,"turn_tune_enable":tune,"integrated_enable":integrated,"stage1_enable":stage1,
            "baseline40_active":baseline,"turn_tune_active":active,"turn90_active":turn90,
            "turn_brake_trial_active":brake,
            "perimeter_trial_active":(not active)}

default=evaluate(0,0,int(macro(vp,"VEHICLE_INTEGRATED_ENABLE").removesuffix("U")),stage_default)
candidate=evaluate(3,1,0,0)
assert default["turn_tune_active"]==0 and default["turn90_active"]==0
assert default["turn_brake_trial_active"]==1
assert candidate["turn_tune_active"]==candidate["turn90_active"]==candidate["turn_brake_trial_active"]==1
assert default["perimeter_trial_active"] is True and candidate["perimeter_trial_active"] is False
sources=[vp_path,vt_path,ac_path,rc_path,ec_path,"3.stm32f407工程/CHASSIS/USER/app_entry.c","3.stm32f407工程/CHASSIS/USER/app_entry.h","3.stm32f407工程/gongxun-f407.uvprojx"]
record={"kind":"static macro expression evaluation; no compile/preprocess/build",
 "head":subprocess.check_output(["git","rev-parse","HEAD"],cwd=REPO,text=True).strip(),
 "default_current_and_head_mapping_same":True,
 "head_field_selection":head_mode,"current_field_selection":current_mode,
 "head_turn_brake_macro":head_turn_macro,"current_turn_brake_macro":current_turn_macro,
 "perimeter_trial_macro":macro(ac,"APP_PERIMETER_TRIAL_ACTIVE"),
 "current_vehicle_stage1_default":stage_default,
 "default_no_radar_mode":default,
 "isolated_candidate_override_only":candidate,
 "candidate_overrides":{"VEHICLE_FIELD_MODE":3,"VEHICLE_TURN_TUNE_ENABLE":1,
                        "VEHICLE_INTEGRATED_ENABLE":0,"VEHICLE_STAGE1_ENABLE":0,
                        "APP_ENTRY_DEBUG":1,"APP_DEBUG_MODE":3,"APP_ROUTE_USE_CUSTOM":1},
 "source_sha256":{p:sha(p) for p in sources},
 "limitations":["Candidate values are an isolated build override scenario, not the active IDE target or a built AXF.",
                 "Candidate must be built from an isolated project copy with the listed overrides.",
                 "APP_PERIMETER_TRIAL_ACTIVE must evaluate to 0 only in tune candidate; 1 in field0.",
                 "No board, serial port, or build was accessed."]}
(OUT/"macro_matrix.json").write_text(json.dumps(record,indent=2),encoding="utf-8")
log=["PASS: HEAD and current field selection both resolve to VEHICLE_FIELD_MODE_NO_RADAR.",
     f"PASS: existing APP_TURN_BRAKE_TRIAL_ACTIVE expression unchanged: {current_turn_macro}",
     f"DEFAULT: {json.dumps(default,sort_keys=True)}",
     f"ISOLATED CANDIDATE OVERRIDES: {json.dumps(candidate,sort_keys=True)}",
     f"Current vehicle_tuning.h Stage1 default={stage_default}; candidate only overrides Stage1=0.",
     f"Perimeter trial default={default['perimeter_trial_active']}; isolated candidate={candidate['perimeter_trial_active']}.",
     "Static macro expression check only; no preprocessor run, build, AXF, or hardware access."]
(OUT/"macro_matrix.log").write_text("\n".join(log)+"\n",encoding="utf-8")
print("\n".join(log))
