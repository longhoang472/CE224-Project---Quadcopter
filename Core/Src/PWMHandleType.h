/*
 * PWMHandleType.h
 *
 *  Created on: Dec 7, 2025
 *      Author: HOANG LONG
 */

#ifndef SRC_PWMHANDLETYPE_H_
#define SRC_PWMHANDLETYPE_H_

#include "main.h"

class PWM_HandleType {
private:
	uint16_t motor1, motor2, motor3, motor4;
public:
	PWM_HandleType();
	void Init(TIM_HandleTypeDef *htim);
	void Calculate_Duty();
	void Set_Duty(TIM_HandleTypeDef *htim);
};

#endif /* SRC_PWMHANDLETYPE_H_ */
