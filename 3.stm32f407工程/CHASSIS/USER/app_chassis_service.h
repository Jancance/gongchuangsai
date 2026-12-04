#ifndef APP_CHASSIS_SERVICE_H
#define APP_CHASSIS_SERVICE_H

#include "app_config.h"
#include <stdint.h>
#if APP_STRAIGHT_DEBUG_ACTIVE
void AppChassis_SpeedTrialKey(void);
void AppChassis_SpeedTrialLog(void);
#if !VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
void AppChassis_SpeedTrialVofaByte(uint8_t byte);
#endif
#endif
#if APP_ZONE2_NAV_ENABLE
void AppChassis_Zone2CanStep(uint32_t slot_ms,uint32_t phase);
#endif

void AppChassis_CanInit(void);
void AppChassis_CanStep(void);
void AppChassis_SafetyCheck(void);
#endif
