#ifndef XC_HEADER_TEMPLATE_H
#define	XC_HEADER_TEMPLATE_H

#include <xc.h>
#ifdef	__cplusplus
extern "C" {
#endif /* __cplusplus */

void initPIC24(void);
void i2c_write(unsigned int reg, unsigned int val);
unsigned long i2c_read(unsigned int reg);
unsigned long i2c_18_bit_read(unsigned int reg);
void initMAX30102();
unsigned int getBPM();

#ifdef	__cplusplus
}
#endif /* __cplusplus */

#endif	/* XC_HEADER_TEMPLATE_H */

