#ifndef __PID_H
#define __PID_H

float My_PID_Velocity(float P, float I, float D, float error, float limit);
float My_PID_Current(float P, float I, float D, float error, float limit);
float My_PID_PLL(float P, float I, float D, float error, float limit);

#endif