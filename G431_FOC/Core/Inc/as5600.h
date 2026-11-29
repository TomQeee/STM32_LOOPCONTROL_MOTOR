#ifndef AS5600_H
#define AS5600_H

#include "main.h"

/* AS5600 magnetic encoder, I2C interface */

#define AS5600_ADDR  0x36   /* 7-bit I2C address */
#define ANGLE_REG    0x0C   /* raw angle register (12-bit) */

/* Read raw angle in degrees [0, 360). Returns -1 on I2C error. */
float AS5600_ReadAngle(I2C_HandleTypeDef *hi2c);

/* Call periodically (main loop) to poll the angle and update the
   continuous (multi-turn) angle. Must NOT be called from ISR. */
void AS5600_Task(I2C_HandleTypeDef *hi2c);

/* Return the cached continuous angle in radians. ISR-safe (no I2C). */
float AS5600_GetContinuousAngle_NoI2C(void);

/* Re-sync the continuous angle to the current raw angle. Call at boot. */
void AS5600_ResetState(I2C_HandleTypeDef *hi2c);

#endif
