/* 
 * File:   NTC.h
 * Author: oksqu
 *
 * Created on November 30, 2026, 11:42:29 PM
 */

#ifndef NTC_H
#define	NTC_H

#ifdef	__cplusplus
extern "C" {
#endif

    void configADC(void);
    float readThermistor(void);
    void initThermistor(void);



#ifdef	__cplusplus
}
#endif

#endif	/* NTC_H */


