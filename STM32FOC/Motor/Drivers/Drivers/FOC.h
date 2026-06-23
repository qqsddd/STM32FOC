#ifndef __FOC_H
#define __FOC_H

void FOC_Init(void);
void setPhaseVoltage(float Uq,float Ud, float angle_el);
float electricalAngle(float shaft_angle, int pole_pairs);
float _normalizeAngle(float angle);
float velocityOpenloop(float target_velocity);
void Motor_Control_Angle(float motor_target);
float Motor_Control_Velocity(float motor_target);
float Motor_Control_Velocity_Current(float motor_target);
float Motor_Control_Angle_Init(void);
float current_transform(float *current_array);
float normalizeAngle(float angle);

#endif
