#include "xc.h"

void initPIC24(void) {
    CLKDIVbits.RCDIV = 0;

    AD1PCFG = 0x9FFF;

    TRISBbits.TRISB8 = 1;
    TRISBbits.TRISB9 = 1;

    I2C1CONbits.I2CEN = 0;
    I2C1BRG = 157; //for 100kHz clock speed
    IFS1bits.MI2C1IF = 0;
    I2C1CONbits.I2CEN = 1;
}

void i2c_write(unsigned int reg, unsigned int val) {
    I2C1CONbits.SEN = 1;
    while(I2C1CONbits.SEN);

    _MI2C1IF = 0;
    I2C1TRN = 0xAE; //write address
    while (!_MI2C1IF || I2C1STATbits.TRSTAT);

    _MI2C1IF = 0;
    I2C1TRN = reg;
    while (!_MI2C1IF || I2C1STATbits.TRSTAT);

    _MI2C1IF = 0;
    I2C1TRN = val;
    while (!_MI2C1IF || I2C1STATbits.TRSTAT);

    I2C1CONbits.PEN = 1;
    while (I2C1CONbits.PEN);
}

unsigned long i2c_read(unsigned int reg) {
    unsigned long data;

    //write register to read
    I2C1CONbits.SEN = 1;
    while (I2C1CONbits.SEN);

    _MI2C1IF = 0;
    I2C1TRN = 0xAE; //write address
    while (!_MI2C1IF || I2C1STATbits.TRSTAT);

    _MI2C1IF = 0;
    I2C1TRN = reg; //reg to read from
    while (!_MI2C1IF || I2C1STATbits.TRSTAT);

    //read byte from register
    I2C1CONbits.RSEN = 1;
    while (I2C1CONbits.RSEN);

    _MI2C1IF = 0;
    I2C1TRN = 0xAF; //read address
    while (!_MI2C1IF || I2C1STATbits.TRSTAT);

    I2C1CONbits.RCEN = 1;
    while (!I2C1STATbits.RBF);
    data = I2C1RCV;

    I2C1CONbits.ACKDT = 1; //done reading
    I2C1CONbits.ACKEN = 1;
    while (I2C1CONbits.ACKEN);

    I2C1CONbits.PEN = 1;
    while (I2C1CONbits.PEN);

    return data;
}

unsigned long i2c_18_bit_read(unsigned int reg) {
    unsigned long bytes = 0;
    
    //write register to read
    I2C1CONbits.SEN = 1;
    while (I2C1CONbits.SEN);

    _MI2C1IF = 0;
    I2C1TRN = 0xAE; //write address
    while (!_MI2C1IF || I2C1STATbits.TRSTAT);

    _MI2C1IF = 0;
    I2C1TRN = reg; //reg to read from
    while (!_MI2C1IF || I2C1STATbits.TRSTAT);

    //read bytes from register
    I2C1CONbits.RSEN = 1;
    while (I2C1CONbits.RSEN);

    _MI2C1IF = 0;
    I2C1TRN = 0xAF; //read address
    while (!_MI2C1IF || I2C1STATbits.TRSTAT);

    //read 3 bytes
    for(int i = 0; i < 3; i++) {
        I2C1CONbits.RCEN = 1;
        while (!I2C1STATbits.RBF);
        bytes |= ((unsigned long)I2C1RCV << (8 * (2 - i)));

        if(i == 2) I2C1CONbits.ACKDT = 1; //send done reading after 3rd byte read
        else I2C1CONbits.ACKDT = 0;
        I2C1CONbits.ACKEN = 1;
        while(I2C1CONbits.ACKEN);
    }
    
    I2C1CONbits.PEN = 1;
    while (I2C1CONbits.PEN);
    
    return bytes & 0x03FFFF; //return only the 3 bytes
    
}

void initMAX30102() {
    i2c_write(0x09, 0x40); //reset mode
    while(i2c_read(0x09) & 0x40);
    
    i2c_write(0x08, 0x50); //set rollover for fifo and sample avg
    i2c_write(0x0A, 0x2F); //set samples/sec, adc range, and pulse width
    //i2c_write(0x0C, 0x0A); //set led current, could reenable with diff mode to indicate sensor on
    i2c_write(0x0D, 0x1F); //set ir led current
    //we might need to tweak vals for better readings
    
    //enable multi led mode, using ir for heartbeat for better readings
    i2c_write(0x09, 0x07);
    i2c_write(0x11, 0x02); //use ir led
}

long bellCurve[] = {172, 321, 579, 927, 1360, 1858, 2390, 2916, 3391, 3768, 4012, 4096, 4012, 3768, 3391, 2916, 2390, 1858, 1360, 927, 579, 321, 172};

float base_val = 0.0f;
long buffer[23];
int buffer_index = 0;

long prev_signal = 0;
long max = 0;
long min = 0;
int pos_edge = 0;
int neg_edge = 0;

int samples_since_beat = 0;
int current_bpm = 0;


//apply bell curve to the values in the buffer, sum them and average for smoother and less impactful changes in signal
long lowPassFIRFilter(long new_sample) {
    buffer[buffer_index] = new_sample;
    
    long total = 0;
    for(int i = 0; i < 23; i++) {
        total += buffer[(buffer_index + 1 + i) % 23] * bellCurve[i];
    }

    buffer_index = (buffer_index + 1) % 23;
    
    return total / 32768;
}

unsigned int getBPM() {
    int write_ptr = i2c_read(0x04) & 0x1F;
    int read_ptr = i2c_read(0x06) & 0x1F;
    int num_samples = (write_ptr - read_ptr) & 0x1F;

    while (num_samples > 0) {
        num_samples--;
        samples_since_beat++;

        long val = i2c_18_bit_read(0x07);

        //if finger isnt on the sensor, reset everything
        if (val < 30000) {
            base_val = 0.0f;
            prev_signal = 0;
            max = 0;
            min = 0;
            pos_edge = 0;
            neg_edge = 0;
            samples_since_beat = 0;
            current_bpm = 0;
            continue;
        }

        //if no baseval yet, then set it to the val recorded, otherwise, apply the exponential moving average
        if (base_val == 0.0f) {
            base_val = (float)val;
        }
        else {
            base_val = (base_val * 0.9375f) + ((float)val * 0.0625f);
        }

        long increase_from_base = val - (long)base_val;
        long curr_signal = lowPassFIRFilter(increase_from_base);

        //start of new wave, is when it crosses over 0, from neg to pos
        if (prev_signal < 0 && curr_signal >= 0) {
            long peak_to_peak = max - min;

            pos_edge = 1;
            neg_edge = 0;
            max = 0;

            //skip the signals parts that jump too high (not part of regular beat), or noise
            if (peak_to_peak > 20 && peak_to_peak < 5000) {
                long interval_ms = (long)samples_since_beat * 10;

                // ignores irregular "beats" with too short or long of a delay between, sets samples since beat to 0 if too long to reset
                if (interval_ms >= 300 && interval_ms <= 1500) {
                    unsigned int instant_bpm = (unsigned int)(60000 / interval_ms);

                    //set to instant bpm if non yet, otherwise exponential moving average again
                    if (current_bpm == 0) {
                        current_bpm = instant_bpm;
                    }
                    else {
                        current_bpm = (current_bpm * 3 + instant_bpm) / 4;
                    }
                    samples_since_beat = 0;
                }
                else if (interval_ms > 1500) {
                    samples_since_beat = 0;
                }
            }
        }

        // negative wave slope
        if (prev_signal > 0 && curr_signal <= 0) {
            pos_edge = 0;
            neg_edge = 1;
            min = 0;
        }

        if (pos_edge && curr_signal > prev_signal) {
            max = curr_signal;
        }
        if (neg_edge && curr_signal < prev_signal) {
            min = curr_signal;
        }

        prev_signal = curr_signal;
    }

    return current_bpm;
}