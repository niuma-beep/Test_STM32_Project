#ifndef AS5600_H
#define AS5600_H

#include "i2c.h"
#include <stdbool.h>
#include <stdio.h>
/* I2C配置 */
#define AS5600_I2C_HANDLE          hi2c1
#define AS5600_I2C_TIMEOUT_BASE    10
#define AS5600_I2C_TIMEOUT_BYTE    1

/* AS5600设备地址 */
#define AS5600_RAW_ADDR            0x36        // 7位地址
#define AS5600_ADDR                (AS5600_RAW_ADDR << 1)

/* 寄存器地址 */
#define AS5600_RAW_ANGLE_REG       0x0C
#define AS5600_ANGLE_REG           0x0E
#define AS5600_STATUS_REG          0x0B
#define AS5600_AGC_REG             0x1A
#define AS5600_MAGNITUDE_REG       0x1B
#define AS5600_BURN_REG            0xFF
#define AS5600_CONF_REG            0x07

/* 分辨率 */
#define AS5600_RESOLUTION          4096        // 12位分辨率
#define AS5600_MAX_RAW_VALUE       4095

/* 状态位掩码 */
#define AS5600_STATUS_MH_MASK      0x08        // 磁场太强
#define AS5600_STATUS_ML_MASK      0x10        // 磁场太弱
#define AS5600_STATUS_MD_MASK      0x20        // 磁场有效

/* 错误码 */
typedef enum {
    AS5600_OK = 0,
    AS5600_ERROR_I2C,
    AS5600_ERROR_NOT_DETECTED,
    AS5600_ERROR_MAGNET_TOO_STRONG,
    AS5600_ERROR_MAGNET_TOO_WEAK,
    AS5600_ERROR_NO_MAGNET,
    AS5600_ERROR_AGC_OVERFLOW
} AS5600_Status_t;

/* 配置结构体 */
typedef struct {
    float zero_offset;          // 零点偏移（弧度）
    float direction;            // 方向系数（1或-1）
    uint8_t filter_alpha;       // 滤波系数（0-255对应0-1）
    uint16_t max_velocity;      // 最大转速（RPM），用于多圈检测
    bool enable_filter;         // 是否启用软件滤波
} AS5600_Config_t;

/* 传感器状态 */
typedef struct {
    uint16_t raw_angle;
    float angle_rad;            // 当前角度（弧度）
    float angle_deg;            // 当前角度（度）
    float velocity_rpm;         // 当前转速（RPM）
    uint8_t agc_value;          // 自动增益值
    uint16_t magnitude;         // 磁场强度
    bool magnet_detected;       // 磁铁是否检测到
    bool magnet_too_strong;     // 磁场是否太强
    bool magnet_too_weak;       // 磁场是否太弱
} AS5600_Info_t;

/* 函数声明 */
AS5600_Status_t AS5600_Init(void);
AS5600_Status_t AS5600_CheckConnection(void);
AS5600_Status_t AS5600_GetRawAngle(uint16_t *raw_angle);
AS5600_Status_t AS5600_GetAngleRad(float *angle,uint16_t raw_angle);
AS5600_Status_t AS5600_GetAngleDeg(float *angle);
AS5600_Status_t AS5600_GetVelocityRPM(float *velocity);
AS5600_Status_t AS5600_GetStatus(AS5600_Info_t *info);
AS5600_Status_t AS5600_SetZeroPosition(void);
AS5600_Status_t AS5600_GetFilteredAngleRad(float *angle,uint16_t x);
AS5600_Status_t AS5600_Calibrate(void);
void Motor_Init(void);

/* 向后兼容的宏定义（保持原有接口） */
#define bsp_as5600Init()         AS5600_Init()
#define bsp_as5600GetRawAngle()  ({ \
    uint16_t raw; \
    AS5600_GetRawAngle(&raw) == AS5600_OK ? raw : 0; \
})
#define bsp_as5600GetAngle()     ({ \
    float angle; \
    AS5600_GetAngleRad(&angle) == AS5600_OK ? angle : 0.0f; \
})

#endif /* AS5600_H */