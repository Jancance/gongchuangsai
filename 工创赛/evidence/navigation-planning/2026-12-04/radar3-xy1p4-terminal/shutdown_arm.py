"""Exercise safety_update from the linked ARM image with simulated hardware."""
import hashlib
import json
from pathlib import Path
import sys
from arm_loader import machine,symbols,write,read,call,check,checks,arm
from unicorn import UC_HOOK_CODE

image=Path(sys.argv[1])
out=Path(__file__).parent/(sys.argv[2] if len(sys.argv)>2 else "shutdown-arm.json")
old="baseline" in out.name
now=5000
powered=[]
fed=[]
chassis_calls=[]
def addr(name):
    return symbols[name][0]
def setv(name,value):
    write(addr(name),"I",value)
def get(name):
    return read(addr(name),"I")[0]
def hook(name,func):
    at=addr(name)&~1
    def invoke(uc,_,__,___):
        value=func(uc.reg_read(arm.UC_ARM_REG_R0))
        if value is not None:
            uc.reg_write(arm.UC_ARM_REG_R0,value)
        uc.reg_write(arm.UC_ARM_REG_PC,uc.reg_read(arm.UC_ARM_REG_LR))
    machine.hook_add(UC_HOOK_CODE,invoke,begin=at,end=at)
def set_chassis(vm):
    chassis_calls.append(vm)
    if not vm:
        setv("g_chassis_auto_cut_vm",0)

hook("xTaskGetTickCount", lambda _:now)
hook("vPortEnterCritical",lambda _:None)
hook("vPortExitCritical",lambda _:None)
hook("Power_Enable",lambda _:powered.append(True))
hook("Power_Disable",lambda _:powered.append(False))
hook("Watchdog_Feed",lambda _:fed.append(now))
hook("ChassisAuto_SafetyUpdate",set_chassis)
def fixture(fault=False, requested=True, arm_vm=True, fresh=True, protect=0, safety=0, rtos=0):
    powered.clear()
    fed.clear()
    chassis_calls.clear()
    setv("g_rtos_fault",rtos)
    setv("g_safety_fault",safety)
    setv("g_safety_ready",1)
    setv("g_startup_axes_vm_request",int(arm_vm))
    setv("g_chassis_auto_active",int(not fault))
    setv("g_chassis_auto_state",10 if fault else 6)
    setv("g_chassis_auto_result",2 if fault else 0)
    setv("g_chassis_auto_cause",2 if fault else 0)
    setv("g_chassis_auto_cut_vm",0)
    setv("s_seen_mask",7)
    for task in range(3):
        call("Safety_Report",task)
    setv("s_was_ready",1)
    setv("s_can_requested",1)
    setv("s_can_was_ready",1)
    setv("s_can_power_tick",now-4000)
    ticks=0x2001F000
    write(ticks,"4I",*([now-1 if fresh else now-1200]*4))
    call("Safety_CanReport",1,15,protect,ticks)
    call("Safety_Update",int(requested),1)


if old:
    fixture(fault=True,requested=False,fresh=False)
    check("old image raises CAN 0x20 after shared VM keeps requesting wheel status",
          get("g_safety_fault")==0x20 and powered==[False] and fed==[])
else:
    fixture(fault=True,requested=False,fresh=False)
    check("stopped fault does not expect CAN or re-enable shared VM",
          get("g_safety_fault")==0 and powered==[False] and chassis_calls==[0] and fed==[now])
    check("latched chassis cause and fault state remain",get("g_chassis_auto_state")==10 and get("g_chassis_auto_cause")==2)
    fixture(fault=True,requested=True,fresh=True,protect=2)
    check("a leftover wheel VM request cannot turn power back on",powered==[False] and chassis_calls==[0])
    fixture(fault=True,requested=True,safety=0x20)
    check("already latched CAN failure is preserved and inhibits watchdog feed",
          get("g_safety_fault")==0x20 and fed==[] and powered==[False])
    fixture(fault=True,rtos=1)
    check("RTOS fault still inhibits watchdog feed",fed==[] and powered==[False])
    fixture(fresh=False)
    check("active wheel feedback timeout still raises CAN 0x20 and inhibits feed",
          get("g_safety_fault")==0x20 and fed==[] and powered==[False])
    fixture(protect=2)
    check("active driver protection still raises CAN 0x40 and inhibits feed",
          get("g_safety_fault")==0x40 and fed==[] and powered==[False])
    fixture()
    check("active healthy chassis still has power and normal feed",powered==[True] and fed==[now])
    setv("s_seen_mask",0)
    call("Safety_Update",1,1)
    check("missing task heartbeat still disables power and inhibits further feed",
          get("g_safety_fault")&7==7 and powered[-1] is False and fed==[now])
out.write_text(json.dumps({"image":str(image),"sha256":hashlib.sha256(image.read_bytes()).hexdigest(),
     "checks":checks,"hardware_accessed":False},indent=2)+"\n")
print(f"{len(checks)} checks passed")
