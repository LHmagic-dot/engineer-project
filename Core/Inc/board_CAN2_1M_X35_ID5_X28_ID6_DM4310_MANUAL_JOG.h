#ifndef BOARD_CAN2_X_DM_SETUP_H
#define BOARD_CAN2_X_DM_SETUP_H
/* User confirmed 2026-12-02: top lift ZDT35 ID5, extension ZDT28 ID6, both X firmware.
 * Both steppers and DM-J4310 share CAN2 PB13 TX / PB12 RX. CAN1 wheels unchanged.
 * Wiring/protocol confirmation is distinct from motion-envelope commissioning. */
#define RC_LEGACY_IMU_ENABLED 0
/* Select at build time. A missing or failed sensor never changes profiles. */
#ifndef RC_ENCODER_MANUAL
#define RC_ENCODER_MANUAL 0
#endif
#define RC_OPS_INSTALLED (!RC_ENCODER_MANUAL)
#define RC_CAN2_PB13_PB12_CONFIRMED 1
/* User confirmed common 1 Mbit/s and authorized manual motion, 2026-12-02.
 * Do not rewrite any motor's persistent bitrate or mode. */
#ifndef RC_CAN2_COMMON_BITRATE
#define RC_CAN2_COMMON_BITRATE 1000000u
#endif
/* Explicit supervised-jog permission, NOT a claim of verified travel/limit wiring.
 * No external limit pins are configured for these three axes; time/speed limits,
 * driver feedback, faults and deadman remain enforced. Never use for auto homing. */
#define RC_MANUAL_COMMISSIONING_AXES_MASK 0x07u
#define RC_LIFT_X_CAN_CONFIRMED 1
#define RC_EXTEND_X_CAN_CONFIRMED 1
#define RC_LIFT_CAN_ID 5
#define RC_EXTEND_CAN_ID 6
/* Explicit preparation verifies RAM-only X open mode; main MCU tracks encoder position. */
#define RC_EXTEND_HOST_TRACKING_ENABLED 1
#define RC_LIFT_LIMITS_DIRECTION_AND_LOAD_VERIFIED 0
#define RC_EXTEND_LIMITS_DIRECTION_AND_LOAD_VERIFIED 0
/* Electrical direction pending manual verification, not inferred from CAD. */
#define RC_LIFT_DIRECTION 1
#define RC_EXTEND_DIRECTION 1
#include "competition_arm.h"
#if !RC_COMPETITION_ARM
#define RC_AXIS_SPEED_LIMIT_RPM10 100
#define RC_AXIS_ACCEL_RPM_S 50
#endif
/* Stop retains stepper enable; a vertical axis needs a physical anti-drop measure. */
#define RC_YAW_24V_WIRING_AND_ENVELOPE_VERIFIED 0
/* User confirmed nameplate 24V variant on 2026-12-03; travel gates remain separate. */
#define RC_YAW_24V_VARIANT_CONFIRMED 1
#define RC_YAW_CAN_ID 1
#define RC_YAW_MASTER_ID 0
/* Proposed PWM mapping only: TIM4 CH1/2/3 PD12/13/14. Never opened by default. */
#define RC_SERVO_PD12_PD13_PD14_VERIFIED 0
/* Servos are outside the current CAN2 task; existing gates remain disabled. */
#define RC_SERVO_SIGNAL_LOSS_STOPS_VERIFIED 0
/* 0=unknown/disabled, 1=confirmed continuous-rotation PWM. 360deg alone is NOT confirmation. */
#define RC_GRIPPER_SERVO_KIND 0
#define RC_TRIM_SERVO_KIND 0
#define RC_CAROUSEL_SERVO_KIND 0
#define RC_GRIPPER_NEUTRAL_US 0
#define RC_TRIM_NEUTRAL_US 0
#define RC_CAROUSEL_NEUTRAL_US 0
#define RC_SERVO_SPAN_US 100
/* Each travel axis requires two independently wired NC limits. Zero pins block that axis.
 * Proposed bank GPIOE; open/disconnected switch reads high and blocks that direction.
 * Verify pin exclusivity on the physical PCB before assigning any bits. */
#define RC_LIMIT_GPIO GPIOE
#define RC_YAW_NEG_PIN 0
#define RC_YAW_POS_PIN 0
#define RC_LIFT_NEG_PIN 0
#define RC_LIFT_POS_PIN 0
#define RC_EXTEND_NEG_PIN 0
#define RC_EXTEND_POS_PIN 0
#define RC_GRIPPER_NEG_PIN 0
#define RC_GRIPPER_POS_PIN 0
#define RC_TRIM_NEG_PIN 0
#define RC_TRIM_POS_PIN 0
#define RC_CAROUSEL_NEG_PIN 0
#define RC_CAROUSEL_POS_PIN 0
#endif
