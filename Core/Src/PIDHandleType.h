/*
 * PIDHandleType.h
 *
 *  Created on: Dec 8, 2025
 *      Author: HOANG LONG
 */

#ifndef SRC_PIDHANDLETYPE_H_
#define SRC_PIDHANDLETYPE_H_

class PID_HandleType {
private:
	float Kp, Ki, Kd;
	float prev_err, total_err;
	float err;
public:
	PID_HandleType(float p, float i, float d);
	void Calculate_Error(float input, float setpoint);
	float Get_Error();
};

#endif /* SRC_PIDHANDLETYPE_H_ */
