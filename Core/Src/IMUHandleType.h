/*
 * IMUHandleType.h
 *
 *  Created on: Dec 7, 2025
 *      Author: HOANG LONG
 */

#ifndef SRC_IMUHANDLETYPE_H_
#define SRC_IMUHANDLETYPE_H_

#include "main.h"
#include "math.h"

#define MPU6050_ADDR (0x68 << 1)
#define WHO_AM_I 0x75
#define PWR_MGMT_1 0x6B
#define SMPLRT_DIV 0x19
#define GYRO_CONFIG 0x1B
#define ACCEL_CONFIG 0x1C
#define ACCEL_XOUT_H 0x3B


class IMU_HandleType {
private:
	float Accel_x, Accel_y, Accel_z, Gyro_x, Gyro_y, Gyro_z;
	float x_angle, y_angle;
	uint32_t lastTime;
public:
	IMU_HandleType();
	void Init(I2C_HandleTypeDef *hi2c);
	void Accel_Read(I2C_HandleTypeDef *hi2c);
	void Gyro_Read(I2C_HandleTypeDef *hi2c);
	void Compute_Angle();
	float Get_y_angle();
	float Get_x_angle();
};

#endif /* SRC_IMUHANDLETYPE_H_ */
