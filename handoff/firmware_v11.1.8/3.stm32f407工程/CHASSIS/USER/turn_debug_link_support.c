#include "app_config.h"
#include <stdint.h>

#if APP_TURN_TUNE_ACTIVE || APP_FORWARD_RESPONSE_TRIAL
/* The shared arm include set expects these task-owned globals even though turn-tune never starts a mission. */
volatile uint32_t g_vehicle_state = 0U;
volatile uint32_t g_vehicle_run_id = 0U;
volatile uint32_t g_vehicle_key = 0U;
#endif
