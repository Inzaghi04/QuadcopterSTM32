#ifndef __PID_CONTROLLER
#define __PID_CONTROLLER
#include <stdio.h>
typedef struct {
	float kp;
	float ki;
	float kd;
	float integral;
	float error_previous;
	float integral_limit;
	float output_limit;
	float last_output;
} __Pid_Controller;
void PID_Init(__Pid_Controller *pid, float kp, float ki, float kd, float integral_limit, float output_limit);
void PID_Reset(__Pid_Controller *pid);
float PID_Compute(__Pid_Controller *pid, float setpoint_angle, float current_angle, float dt);
#endif