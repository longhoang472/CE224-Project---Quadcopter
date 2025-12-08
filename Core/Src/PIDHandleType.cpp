/*
 * PIDHandleType.cpp
 *
 *  Created on: Dec 8, 2025
 *      Author: HOANG LONG
 */

#include "PIDHandleType.h"

PID_HandleType::PID_HandleType(float p, float i, float d) {
	Kp = p;
	Ki = i;
	Kd = d;
	prev_err =0;
	total_err = 0;
}

void PID_HandleType::Calculate_Error(float input, float setpoint){
	float current_err = setpoint - input;
	float p = Kp*current_err;
	total_err+=current_err;
	float i = Ki*total_err;
	float d = Kd*(current_err - prev_err);
	prev_err = current_err;
	err = p+i+d;
}

float PID_HandleType::Get_Error(){
	return err;
}
