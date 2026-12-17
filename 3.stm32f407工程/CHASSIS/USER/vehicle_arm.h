#ifndef VEHICLE_ARM_H
#define VEHICLE_ARM_H
#include "../../USER/vehicle_parameters.h"
extern volatile uint32_t g_vehicle_arm_state,g_vehicle_arm_cause,g_vehicle_arm_dm_owned,g_vehicle_arm_axis_owned;
extern volatile float g_vehicle_lift_current_deg;
extern volatile uint32_t g_vehicle_lift_feedback_valid;
extern volatile uint32_t g_vehicle_arm_stop_pending,g_vehicle_arm_stop_result;
uint32_t VehicleArm_Begin(const VehicleArmRow *row,uint32_t item);
void VehicleArm_Service(void);
void VehicleArm_Cancel(void);
uint32_t VehicleArm_Busy(void);
uint32_t VehicleArm_ReferencesReady(void);
uint32_t VehicleArm_Exchange(uint8_t address,const uint8_t *q,uint8_t n,uint8_t reply_n,void *out);
extern volatile uint32_t g_extension_calibration_only;
extern volatile uint32_t g_extension_cal_state,g_extension_cal_cause,g_extension_cal_samples;
extern volatile uint32_t g_extension_cal_options,g_extension_cal_encoder_before,g_extension_cal_encoder_after;
extern volatile int32_t g_extension_cal_position_before,g_extension_cal_position_after,g_extension_cal_target_raw;
uint32_t VehicleArm_BeginExtensionCalibration(void);

#include "source_parallel_flow.h"
extern volatile uint32_t g_vehicle_lift_reference_valid;
extern volatile uint32_t g_it_request,g_it_state,g_it_cause,g_it_rejected,g_it_action,g_it_sequence;
extern volatile uint32_t g_it_axes,g_it_elapsed_ms,g_it_lift_permit;
extern volatile float g_it_dm_deg,g_it_extension_mm,g_it_lift_pulses;
void Integration10_Service(void);
void SourceCycle_KeyEvent(void);
void SourceCycle_ScanService(void);
/* Read-only arbitration: prepared source stow may overlap body travel. */
uint32_t VehicleArm_SourceParallelAllowsBody(void);
uint32_t VehicleArm_BeginSourceParallel(const SPF_Command*,uint32_t,uint32_t);
uint32_t VehicleArm_SourceParallelCanAllowed(uint8_t,const uint8_t*,uint32_t);
extern volatile uint32_t g_source_parallel_state,g_source_parallel_cause,g_source_parallel_stop_mask;
uint32_t VehicleArm_SourceParallelAbsoluteAscent(void);
uint32_t VehicleArm_PositionChainActive(void);
void VehicleArm_SourceParallelMonitorService(void);
#endif
