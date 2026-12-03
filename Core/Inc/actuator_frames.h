#ifndef ACTUATOR_FRAMES_H
#define ACTUATOR_FRAMES_H
#include <stdbool.h>
#include <stdint.h>
/* X firmware: signed 0.1 RPM, acceleration in RPM/s. CAN payload excludes address. */
bool AF_ZdtXSpeed(int16_t rpm10,uint16_t acceleration_rpm_s,uint8_t out[8]);
bool AF_ZdtXReadSpeed(const uint8_t *data,uint8_t length,int16_t *rpm10);
bool AF_ZdtHealthy(uint8_t calibration_flags,uint8_t motor_flags);
bool AF_ContinuousPwm(uint16_t neutral_us,uint16_t span_us,int16_t effort,uint16_t *out);
#endif
