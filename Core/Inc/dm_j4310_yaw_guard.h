#ifndef DM_J4310_YAW_GUARD_H
#define DM_J4310_YAW_GUARD_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
    DM_PERIOD_MS = 10, DM_FEEDBACK_MS = 100, DM_PARAM_MS = 150,
    DM_START_MS = 200, DM_MAX_GAP_MS = 30, DM_RAMP_MS = 2000,
    DM_HOLD_MS = 5000, DM_STOP_MS = 1000, DM_SETTLE_MS = 1500,
    DM_STABLE_MS = 200, DM_TIMEOUT_COUNTS = 2000
};
/* Position-tracking guards: a stalled shaft faults before Kp*error exceeds
 * about Kp*DM_TRACK_RAD, and a run must fit inside the +/-PMAX mapping. */
#define DM_TRACK_RAD 0.1f
#define DM_PMAX_MARGIN_RAD 0.5f
#define DM_TORQUE_LIMIT_NM 1.5f
typedef struct { uint16_t id; uint8_t len; uint8_t data[8]; } DM_Frame;
typedef struct { float pmax, vmax, tmax; } DM_Limits;
typedef struct {
    float position, velocity, torque;
    uint8_t status, mos_c, rotor_c;
} DM_Feedback;
typedef struct {
    uint16_t motor_id, master_id;
    float velocity, kp, kd, current_fraction;
    bool supply_24v_verified; /* Hardware variant, not inferred from UV_Value. */
} DM_Config;
typedef enum {
    DM_IDLE, DM_PRECHECK, DM_WAIT_DISABLED, DM_WAIT_PRIMED, DM_WAIT_ENABLED, DM_RUNNING,
    DM_STOPPING, DM_SETTLING, DM_WAIT_OFF, DM_DONE, DM_FAULT
} DM_State;
typedef enum {
    DM_OK, DM_BAD_CONFIG, DM_PARAMETER_TIMEOUT, DM_BAD_PARAMETER,
    DM_NO_FEEDBACK, DM_MOTOR_ERROR, DM_TOO_FAST, DM_TOO_FAR,
    DM_TOO_HOT, DM_LOOP_LATE, DM_TX_ERROR, DM_EMERGENCY, DM_SENSOR_JUMP,
    DM_STOP_TIMEOUT, DM_TRACKING, DM_OVER_TORQUE
} DM_Fault;
typedef bool (*DM_Send)(void *user, const DM_Frame *frame);
typedef struct {
    DM_Config config;
    DM_Limits limits;
    DM_Send send;
    void *user;
    DM_State state;
    DM_Fault fault;
    DM_Feedback feedback;
    bool armed, waiting, have_feedback, have_position, stable;
    uint8_t step;
    uint32_t now, state_at, last_poll, last_tx, last_rx, request_at;
    uint32_t run_at, stable_at, target_at;
    float command_velocity, stop_velocity, previous_position, travel, current_limit;
    float target_position,fault_velocity;
    float supply_uv,supply_voltage;
    uint8_t parameter_register;
    uint32_t parameter_bits,parameter_at;
    bool manual,manual_cancel;
    float manual_velocity;
    uint32_t manual_ms;
} DM_Controller;

bool DM_PackMIT(uint16_t id, DM_Limits limits, float p, float v,
                float kp, float kd, float torque, DM_Frame *out);
bool DM_DecodeFeedback(const DM_Frame *frame, uint16_t motor_id,
                       uint16_t master_id, DM_Limits limits, DM_Feedback *out);
float DM_Smooth(float fraction);
float DM_ProfileVelocity(uint32_t elapsed_ms, float velocity);
void DM_Init(DM_Controller *m, DM_Config config, DM_Send send, void *user);
bool DM_Arm(DM_Controller *m);
bool DM_Start(DM_Controller *m, uint32_t now);
void DM_Stop(DM_Controller *m, uint32_t now);
void DM_Emergency(DM_Controller *m, DM_Fault fault, uint32_t now);
void DM_OnFrame(DM_Controller *m, const DM_Frame *frame, uint32_t now);
void DM_Poll(DM_Controller *m, uint32_t now);
bool DM_Reset(DM_Controller *m);
bool DM_CancelManual(DM_Controller *,uint32_t);
bool DM_ManualJog(DM_Controller *m,float velocity,uint32_t now);
bool DM_Active(const DM_Controller *m);
const char *DM_StateName(DM_State state);
const char *DM_FaultName(DM_Fault fault);
#endif
