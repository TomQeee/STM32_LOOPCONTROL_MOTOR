#include "as5600.h"

static float angle_prev = 0.0f;            /* last raw angle (rad) */
static float shaft_angle_continuous = 0.0f; /* multi-turn angle (rad) */

/* Read raw angle in degrees, return -1 on I2C failure */
static float AS5600_ReadRawDeg(I2C_HandleTypeDef *hi2c)
{
    uint8_t reg = ANGLE_REG;
    uint8_t data[2] = {0};

    if (HAL_I2C_Master_Transmit(hi2c, (AS5600_ADDR << 1), &reg, 1, 100) != HAL_OK)
        return -1.0f;
    if (HAL_I2C_Master_Receive(hi2c, (AS5600_ADDR << 1), data, 2, 100) != HAL_OK)
        return -1.0f;

    uint16_t raw = ((uint16_t)data[0] << 8) | data[1];
    raw &= 0x0FFF;   /* 12-bit */
    return (float)raw * 360.0f / 4096.0f;
}

float AS5600_ReadAngle(I2C_HandleTypeDef *hi2c)
{
    return AS5600_ReadRawDeg(hi2c);
}

void AS5600_Task(I2C_HandleTypeDef *hi2c)
{
    float deg = AS5600_ReadRawDeg(hi2c);
    if (deg < 0.0f)
        return;   /* I2C error, keep previous state */

    float ang = deg * 3.14159265f / 180.0f;

    /* unwrap the 0->2pi discontinuity to build a continuous angle */
    float diff = ang - angle_prev;
    if (diff >  3.14159265f)      diff -= 6.2831853f;
    else if (diff < -3.14159265f) diff += 6.2831853f;

    shaft_angle_continuous += diff;
    angle_prev = ang;
}

float AS5600_GetContinuousAngle_NoI2C(void)
{
    return shaft_angle_continuous;
}

void AS5600_ResetState(I2C_HandleTypeDef *hi2c)
{
    float deg = AS5600_ReadRawDeg(hi2c);
    if (deg >= 0.0f)
    {
        angle_prev = deg * 3.14159265f / 180.0f;
        shaft_angle_continuous = angle_prev;
    }
}
