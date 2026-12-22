#ifndef HEARTBEAT_SENSOR_H
#define HEARTBEAT_SENSOR_H

void i2c_write(int reg, int val);
long i2c_read(int reg);
long i2c_18_bit_light_value_read();
long lowPassFilter(long sample);
int getMedianBPM(int *arr, int count);
void resetState();
void initMAX30102();
int getBPM();

#endif