#ifndef __AS5600_H
#define __AS5600_H

struct AS5600_I2CConfig_s
{
		int chip_address;
		int bit_resolution;
		int angle_register;
		int data_start_bit;
};

int getRawAngle(void);
float getAngle(void);
float getAngle_Without_track(void);
float getVelocity(void);

#endif
