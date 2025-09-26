#include "PID_Controller.h"
void PID_Init(__Pid_Controller *pid, float kp, float ki, float kd, float integral_limit, float output_limit)
{
	pid->kp = kp;
	pid->ki = ki;
	pid->kd = kd;
	pid->integral_limit = integral_limit;
	pid->output_limit = output_limit;
	pid->integral = 0.0f;
  pid->error_previous = 0.0f;
  pid->last_output = 0.0f;
}
void PID_Reset(__Pid_Controller *pid)
{
	pid->integral = 0.0f;
  pid->error_previous = 0.0f;
  pid->last_output = 0.0f;
}
float PID_Compute(__Pid_Controller *pid, float setpoint_angle, float current_angle, float dt)
{
	if (dt <= 0)
	{
		return pid->last_output;
	}
	float error = setpoint_angle - current_angle;
	float P_out = pid->kp * error;
	pid->integral = error * dt;
	if(pid->integral > pid->integral_limit) {
        pid->integral = pid->integral_limit;
    } else if (pid->integral < -pid->integral_limit) {
        pid->integral = -pid->integral_limit;
    }	
	float I_out = pid->ki * pid->integral;
	float deriv = (error - pid->error_previous) / dt;
  float D_out = pid->kd * deriv;
	pid->error_previous = error;
	float output = P_out + I_out + D_out;
	if (output > pid->output_limit)
	{
		output = pid->output_limit;
	} else if (output < - pid->output_limit)
	{
		output = - pid->output_limit;
	}
	pid->last_output = output;
	return output;
}