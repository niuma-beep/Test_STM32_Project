#include "AS5600.h"
#include "math.h"
#include <string.h>

/* 宏定义 */
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif
#define _2PI 6.28318530717958647692f
#define RAD_TO_DEG 57.2957795130823208768f
#define DEG_TO_RAD 0.01745329251994329577f

/* 本地全局变量 */
static AS5600_Config_t config = {
    .zero_offset = 0.0f,
    .direction = 1.0f,
    .filter_alpha = 50,          // 对应0.2滤波系数 (50/255≈0.2)
    .max_velocity = 6000,        // 最大转速6000RPM
    .enable_filter = true
};

AS5600_Info_t sensor_info = {0};
static float filtered_angle = 0.0f;
//static uint32_t last_read_time = 0;
static float last_angle = 0.0f;

/* 多圈计数变量 */
static float angle_data_prev = 0.0f;
static float full_rotation_offset = 0.0f;

/* 本地函数声明 */
static AS5600_Status_t I2C_WriteRegister(uint8_t reg, uint8_t *data, uint8_t len);
static AS5600_Status_t I2C_ReadRegister(uint8_t reg, uint8_t *data, uint8_t len);
static AS5600_Status_t UpdateAngleWithMultiTurn(float raw_angle, float *output_angle);
static float ApplyLowPassFilter(float new_value, float old_value, uint8_t alpha);

/**
 * @brief 初始化AS5600传感器
 * @return AS5600状态
 */
AS5600_Status_t AS5600_Init(void)
{
    AS5600_Status_t status;
    
    /* 检查I2C连接 */
    status = AS5600_CheckConnection();
    if (status != AS5600_OK) {
        return status;
    }
    
    /* 获取初始角度 */
    uint16_t raw_angle;
    status = AS5600_GetRawAngle(&raw_angle);
    if (status != AS5600_OK) {
        return status;
    }
    
    /* 初始化变量 */
    angle_data_prev = (float)raw_angle;
    full_rotation_offset = 0.0f;
    filtered_angle = (raw_angle / (float)AS5600_RESOLUTION) * _2PI;
    last_angle = filtered_angle;
    //last_read_time = HAL_GetTick();
    
    /* 检查磁场状态 */
    AS5600_Info_t info;
    status = AS5600_GetStatus(&info);
    if (status != AS5600_OK) {
        return status;
    }
    
    /* 输出初始化信息 */
    if (!info.magnet_detected) {
        return AS5600_ERROR_NO_MAGNET;
    }
//    if (info.magnet_too_weak) {
//        return AS5600_ERROR_MAGNET_TOO_WEAK;
//    }
    if (info.magnet_too_strong) {
        return AS5600_ERROR_MAGNET_TOO_STRONG;
    }
    
    return AS5600_OK;
}

/**
 * @brief 检查AS5600连接状态
 * @return AS5600状态
 */
AS5600_Status_t AS5600_CheckConnection(void)
{
    uint8_t status_reg;
    AS5600_Status_t status = I2C_ReadRegister(AS5600_STATUS_REG, &status_reg, 1);
    
    if (status != AS5600_OK) {
        return AS5600_ERROR_I2C;
    }
    
    return AS5600_OK;
}

/**
 * @brief 读取原始角度值（0-4095）
 * @param raw_angle 原始角度值输出
 * @return AS5600状态
 */
AS5600_Status_t AS5600_GetRawAngle(uint16_t *raw_angle)
{
    uint8_t buffer[2] = {0};
    AS5600_Status_t status;
    
    /* 读取原始角度寄存器（0x0C） */
    status = I2C_ReadRegister(AS5600_RAW_ANGLE_REG, buffer, 2);
    if (status != AS5600_OK) {
        return status;
    }
    
    /* 组合16位数据（高位在前） */
    *raw_angle = ((uint16_t)buffer[0] << 8) | (uint16_t)buffer[1];
    
    /* 保存到传感器信息 */
    sensor_info.raw_angle = *raw_angle;           //4096制
    
    return AS5600_OK;
}

/**
 * @brief 获取角度值（弧度），带多圈计数
 * @param angle 角度输出（弧度）
 * @return AS5600状态
 */
AS5600_Status_t AS5600_GetAngleRad(float *angle,uint16_t raw_angle)
{
    float current_angle;
    AS5600_Status_t status;
    
//    /* 读取原始角度 */
    //status = AS5600_GetRawAngle(&raw_angle);           //raw_angle 4096制
//    if (status != AS5600_OK) {
//        return status;
//    }
    
    /* 计算当前角度并处理多圈计数 */
    status = UpdateAngleWithMultiTurn((float)raw_angle, &current_angle); 
    if (status != AS5600_OK) {
        return status;
    }
    
    /* 应用方向校正和零点偏移 */
    current_angle = config.direction * current_angle + config.zero_offset;
    
    /* 归一化到0-2π范围 */
    while (current_angle >= _2PI) current_angle -= _2PI;
    while (current_angle < 0) current_angle += _2PI;
    
    /* 保存角度值 */
    sensor_info.angle_rad = current_angle;                //弧度制
    sensor_info.angle_deg = current_angle * RAD_TO_DEG;   //角度制
    
    /* 计算速度 */
    //uint32_t current_time = HAL_GetTick();
    float delta_time = 2 / 1000.0f; // 转换为秒，经过的时间
    
    if (delta_time > 0.001f)      // 最小时间间隔1ms
	{  
        float delta_angle = current_angle - last_angle;
        
        /* 角度差归一化处理 */
        if (delta_angle > M_PI) delta_angle -= _2PI;
        if (delta_angle < -M_PI) delta_angle += _2PI;
        
        /* 计算角速度（rad/s）并转换为RPM */
        float angular_velocity = delta_angle / delta_time;             //计算角速度
        sensor_info.velocity_rpm = angular_velocity * 60.0f / _2PI;    //计算转速
        
        last_angle = current_angle;      //更新上一次角度值
//        last_read_time = current_time;   //更新上一次读取的时间
    }
    
    *angle = current_angle;
    return AS5600_OK;
}

/**
 * @brief 获取角度值（度）
 * @param angle 角度输出（度）
 * @return AS5600状态
 */
//AS5600_Status_t AS5600_GetAngleDeg(float *angle)
//{
//    float angle_rad;
//    AS5600_Status_t status = AS5600_GetAngleRad(&angle_rad);
//    
//    if (status == AS5600_OK) {
//        *angle = angle_rad * RAD_TO_DEG;
//    }
//    
//    return status;
//}

/**
 * @brief 获取滤波后的角度值
 * @param angle 滤波后的角度输出（弧度）
 * @return AS5600状态
 */
AS5600_Status_t AS5600_GetFilteredAngleRad(float *angle,uint16_t x)
{
    float current_angle;
    AS5600_Status_t status = AS5600_GetAngleRad(&current_angle,x);
    
//    if (status != AS5600_OK) {
//        return status;
//    }
    
    if (config.enable_filter)           //判断是否开始低通滤波
	{
        float alpha = config.filter_alpha / 255.0f;
        filtered_angle = ApplyLowPassFilter(current_angle, filtered_angle, alpha);      //低通滤波器函数
        *angle = filtered_angle;
    } 
	else 
	{
        *angle = current_angle;
    }
    
    return AS5600_OK;
}

/**
 * @brief 获取当前转速
 * @param velocity 转速输出（RPM）
 * @return AS5600状态
 */
//AS5600_Status_t AS5600_GetVelocityRPM(float *velocity)
//{
//	/* 先获取角度以更新速度计算 */
//	float angle;
//	AS5600_Status_t status = AS5600_GetAngleRad(&angle);

//	if (status == AS5600_OK) {
//	*velocity = sensor_info.velocity_rpm;
//	}

//	return status;
//}

/**
 * @brief 获取AS5600状态信息
 * @param info 状态信息输出
 * @return AS5600状态
 */
AS5600_Status_t AS5600_GetStatus(AS5600_Info_t *info)
{
    uint8_t status_reg;
    AS5600_Status_t status;
    
    /* 读取状态寄存器 */
    status = I2C_ReadRegister(AS5600_STATUS_REG, &status_reg, 1);
    if (status != AS5600_OK) {
        return status;
    }
    
    /* 解析状态位 */
    sensor_info.magnet_detected = (status_reg & AS5600_STATUS_MD_MASK);
    //sensor_info.magnet_too_weak = (status_reg & AS5600_STATUS_ML_MASK);
    sensor_info.magnet_too_strong = (status_reg & AS5600_STATUS_MH_MASK);
    
    /* 读取AGC值 */
    status = I2C_ReadRegister(AS5600_AGC_REG, &sensor_info.agc_value, 1);
    if (status != AS5600_OK) {
        return status;
    }
    
    /* 读取磁场强度 */
    uint8_t mag_buffer[2];
    status = I2C_ReadRegister(AS5600_MAGNITUDE_REG, mag_buffer, 2);
    if (status == AS5600_OK) {
        sensor_info.magnitude = ((uint16_t)mag_buffer[0] << 8) | (uint16_t)mag_buffer[1];
    }
    
    /* 检查AGC是否溢出 */
    if (sensor_info.agc_value == 0xFF) {
        sensor_info.magnet_too_weak = true;
    }
    if (sensor_info.agc_value == 0x00) {
        sensor_info.magnet_too_strong = true;
    }
    
    /* 复制到输出 */
    if (info != NULL) {
        memcpy(info, &sensor_info, sizeof(AS5600_Info_t));
    }
    
    return AS5600_OK;
}

/**
 * @brief 设置当前位置为零点
 * @return AS5600状态
 */
AS5600_Status_t AS5600_SetZeroPosition(void)
{
    uint16_t raw_angle;
    AS5600_Status_t status = AS5600_GetRawAngle(&raw_angle);
    
    if (status == AS5600_OK) {
        /* 计算零点偏移 */
        float current_angle = (raw_angle / (float)AS5600_RESOLUTION) * _2PI;
        config.zero_offset = -current_angle;
        
        /* 重置多圈计数 */
        angle_data_prev = (float)raw_angle;
        full_rotation_offset = 0.0f;
    }
    
    return status;
}

/**
 * @brief 校准传感器（可选功能）
 * @return AS5600状态
 */
AS5600_Status_t AS5600_Calibrate(void)
{
    AS5600_Info_t info;
    AS5600_Status_t status = AS5600_GetStatus(&info);
    
    if (status != AS5600_OK) {
        return status;
    }
    
    /* 检查磁场状态 */
    if (!info.magnet_detected) {
        return AS5600_ERROR_NO_MAGNET;
    }
    
    if (info.magnet_too_weak) {
        return AS5600_ERROR_MAGNET_TOO_WEAK;
    }
    
    if (info.magnet_too_strong) {
        return AS5600_ERROR_MAGNET_TOO_STRONG;
    }
    
    /* 建议的AGC范围：10-250 */
    if (info.agc_value < 10 || info.agc_value > 250) {
        return AS5600_ERROR_AGC_OVERFLOW;
    }
    
    return AS5600_OK;
}

/* ==================== 本地函数实现 ==================== */

/**
 * @brief I2C写寄存器
 */
static AS5600_Status_t I2C_WriteRegister(uint8_t reg, uint8_t *data, uint8_t len)
{
    uint8_t buffer[16];
    
    if (len > 15) {
        return AS5600_ERROR_I2C;
    }
    
    buffer[0] = reg;
    memcpy(&buffer[1], data, len);
    
    HAL_StatusTypeDef hal_status = HAL_I2C_Mem_Write(&AS5600_I2C_HANDLE,
                                                          AS5600_ADDR,
														  reg,
														  I2C_MEMADD_SIZE_8BIT,
                                                          buffer,
                                                          len + 1,
                                                          AS5600_I2C_TIMEOUT_BASE + len * AS5600_I2C_TIMEOUT_BYTE);
    
    return (hal_status == HAL_OK) ? AS5600_OK : AS5600_ERROR_I2C;
}

/**
 * @brief I2C读寄存器
 */
static AS5600_Status_t I2C_ReadRegister(uint8_t reg, uint8_t *data, uint8_t len)
{
    HAL_StatusTypeDef hal_status;
    
    /* 先写寄存器地址 */
    hal_status = HAL_I2C_Master_Transmit(&AS5600_I2C_HANDLE,
                                        AS5600_ADDR,
                                        &reg,
                                        1,
                                        AS5600_I2C_TIMEOUT_BASE + AS5600_I2C_TIMEOUT_BYTE);
    
    if (hal_status != HAL_OK) {
        return AS5600_ERROR_I2C;
    }
    
    /* 然后读取数据 */
    hal_status = HAL_I2C_Mem_Read(&AS5600_I2C_HANDLE,
                                       AS5600_ADDR | 0x01,
									   reg,
									   I2C_MEMADD_SIZE_8BIT,
                                       data,
                                       len,
                                       AS5600_I2C_TIMEOUT_BASE + len * AS5600_I2C_TIMEOUT_BYTE);
    
    return (hal_status == HAL_OK) ? AS5600_OK : AS5600_ERROR_I2C;
}

/**
 * @brief 更新角度值，处理多圈计数
 */
static AS5600_Status_t UpdateAngleWithMultiTurn(float raw_angle, float *output_angle)
{
    /* 计算角度差值 */
    float d_angle = raw_angle - angle_data_prev;
    
    /* 计算最大允许的角度变化（基于最大转速） */
    float max_change_per_ms = (config.max_velocity / 60000.0f) * AS5600_RESOLUTION; // 每次检测允许的最大变化   4096制
    float time_since_last = 1; // ms    计算相邻两次执行时间差
    
    if (time_since_last > 0) {
        float max_allowed_change = max_change_per_ms * time_since_last * 1.5f; // 加50%余量
        
        /* 如果角度变化超过阈值且小于最大允许变化，认为是多圈跳变 */
        if (fabsf(d_angle) > (0.8f * AS5600_RESOLUTION) && 
            fabsf(d_angle) < (AS5600_RESOLUTION - max_allowed_change)) {
            /* 更新多圈偏移 */
            full_rotation_offset += (d_angle > 0) ? -_2PI : _2PI;
        }
    }
    
    /* 更新上一个角度值 */
    angle_data_prev = raw_angle;
    
    /* 计算最终角度 */
    *output_angle = full_rotation_offset + (raw_angle / (float)AS5600_RESOLUTION) * _2PI;
    
    return AS5600_OK;
}

/**
 * @brief 应用低通滤波器
 */
static float ApplyLowPassFilter(float new_value, float old_value, uint8_t alpha)
{
    float alpha_f = alpha / 255.0f;
    return alpha_f * new_value + (1.0f - alpha_f) * old_value;
}
/* 初始化函数 */
void Motor_Init(void)
{
    AS5600_Status_t status;
    
    /* 初始化AS5600 */
    status = AS5600_Init();
    
    if (status == AS5600_OK) {
        //printf("AS5600初始化成功\n");
        
        /* 校准传感器 */
        status = AS5600_Calibrate();
        if (status == AS5600_OK) {
            //printf("AS5600校准成功\n");
        } else {
            //printf("AS5600校准失败: %d\n", status);
        }
        
        /* 设置当前位置为零点 */
        AS5600_SetZeroPosition();
        //printf("零点已设置\n");
        
    } else {
        //printf("AS5600初始化失败: %d\n", status);
    }
}