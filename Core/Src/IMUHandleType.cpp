/*
 * IMUHandleType.cpp
 *
 *  Created on: Dec 7, 2025
 *      Author: HOANG LONG
 */

#include "IMUHandleType.h"

IMU_HandleType::IMU_HandleType() {
	Accel_x = 0;
	Accel_y = 0;
	Accel_z = 0;
	Gyro_x = 0;
	Gyro_y = 0;
	Gyro_z = 0;
    x_angle = 0;
    y_angle  = 0;
    lastTime = HAL_GetTick();
}

void IMU_HandleType::Init(I2C_HandleTypeDef *hi2c){
	uint8_t check;
	uint8_t Data;
	HAL_I2C_Mem_Read (hi2c, MPU6050_ADDR, WHO_AM_I, 1, &check, 1, 1000);  // read WHO_AM_I
	if (check != 0x68)  // 0x68 will be returned by the sensor if everything goes well
	{
		return;
	}
	Data = 0x00;
	HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, PWR_MGMT_1, 1, &Data, 1, 1000); //select internal clock to 8 MHz
	Data = 0x07;
	HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, SMPLRT_DIV, 1, &Data, 1, 1000); //Sampling rate = 8kHz
	Data = 0x00;
	HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, ACCEL_CONFIG, 1, &Data, 1, 1000); //Set accelerometer range 2g
	HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, GYRO_CONFIG, 1, &Data, 1, 1000); //Set gyroscope range 250 deg/s
}

void IMU_HandleType::Accel_Read(I2C_HandleTypeDef *hi2c){
	uint8_t Rec_Data[6];
	HAL_I2C_Mem_Read (hi2c, MPU6050_ADDR, ACCEL_XOUT_H, 1, Rec_Data, 6, 1000); //read accelerometer value
	int16_t Accel_X_RAW = (int16_t)(Rec_Data[0] << 8 | Rec_Data [1]); //combine higher reg with lower reg of value
	int16_t Accel_Y_RAW = (int16_t)(Rec_Data[2] << 8 | Rec_Data [3]);
	int16_t Accel_Z_RAW = (int16_t)(Rec_Data[4] << 8 | Rec_Data [5]);
	Accel_x = (float)Accel_X_RAW/16384.0; //standardize value into 'g' format
	Accel_y = (float)Accel_Y_RAW/16384.0;
	Accel_z = (float)Accel_Z_RAW/16384.0;
}

void IMU_HandleType::Gyro_Read(I2C_HandleTypeDef *hi2c){
	uint8_t Rec_Data[6];
	HAL_I2C_Mem_Read (hi2c, MPU6050_ADDR, 0x43, 1, Rec_Data, 6, 1000); //read gyroscope
	int16_t Gyro_X_RAW = (int16_t)(Rec_Data[0] << 8 | Rec_Data [1]); //combine value
	int16_t Gyro_Y_RAW = (int16_t)(Rec_Data[2] << 8 | Rec_Data [3]);
	int16_t Gyro_Z_RAW = (int16_t)(Rec_Data[4] << 8 | Rec_Data [5]);
	Gyro_x = (float)Gyro_X_RAW/131.0; //standardize value into 'g' format
	Gyro_y = (float)Gyro_Y_RAW/131.0;
	Gyro_z = (float)Gyro_Z_RAW/131.0;
}

void IMU_HandleType::Compute_Angle() {
    float accRoll  = atan2(Accel_y, Accel_z) * 180.0f / M_PI;
    float accPitch = atan2(-Accel_x, sqrt(Accel_y * Accel_y + Accel_z * Accel_z)) * 180.0f / M_PI;

    uint32_t now = HAL_GetTick();
    float dt = (now - lastTime) / 1000.0f;
    lastTime = now;

    float gyroRollRate  = Gyro_y;
    float gyroPitchRate = Gyro_x;

    y_angle  += gyroRollRate  * dt;
    x_angle += gyroPitchRate * dt;

    const float alpha = 0.98f;

    y_angle  = alpha * y_angle  + (1.0f - alpha) * accRoll;
    x_angle = alpha * x_angle + (1.0f - alpha) * accPitch;
}


float IMU_HandleType::Get_x_angle(){
	return x_angle;
}

float IMU_HandleType::Get_y_angle(){
	return y_angle;
}
