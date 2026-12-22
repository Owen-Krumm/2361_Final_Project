#include "xc.h"
#include "heartbeat_sensor.h"

void i2c_write(int reg, int val) {
    I2C1CONbits.SEN = 1; //start enable
    while(I2C1CONbits.SEN);

    _MI2C1IF = 0;
    I2C1TRN = 0xAE; //write
    while(!_MI2C1IF || I2C1STATbits.TRSTAT);

    _MI2C1IF = 0;
    I2C1TRN = reg; //reg to write to
    while(!_MI2C1IF || I2C1STATbits.TRSTAT);

    _MI2C1IF = 0;
    I2C1TRN = val; //val to write
    while(!_MI2C1IF || I2C1STATbits.TRSTAT);

    I2C1CONbits.PEN = 1; //stop
    while(I2C1CONbits.PEN);
}

long i2c_read(int reg) {
    long data;

    I2C1CONbits.SEN = 1; //start enable
    while(I2C1CONbits.SEN);

    _MI2C1IF = 0;
    I2C1TRN = 0xAE; //write address
    while(!_MI2C1IF || I2C1STATbits.TRSTAT);

    _MI2C1IF = 0;
    I2C1TRN = reg; //reg to read
    while(!_MI2C1IF || I2C1STATbits.TRSTAT);

    I2C1CONbits.RSEN = 1; //repeat start
    while(I2C1CONbits.RSEN);

    _MI2C1IF = 0;
    I2C1TRN = 0xAF; //read address
    while(!_MI2C1IF || I2C1STATbits.TRSTAT);

    I2C1CONbits.RCEN = 1; //receive enable
    while(!I2C1STATbits.RBF);
    data = I2C1RCV;

    I2C1CONbits.ACKDT = 1; //nack
    I2C1CONbits.ACKEN = 1;
    while(I2C1CONbits.ACKEN);

    I2C1CONbits.PEN = 1; //stop
    while(I2C1CONbits.PEN);

    return data;
}

//18 bit read for 18 bit adc value from heartbeat sensor
long i2c_18_bit_light_value_read() {
    long bytes = 0;

    I2C1CONbits.SEN = 1; //start enable
    while(I2C1CONbits.SEN);

    _MI2C1IF = 0;
    I2C1TRN = 0xAE; //send write address
    while(!_MI2C1IF || I2C1STATbits.TRSTAT);

    _MI2C1IF = 0;
    I2C1TRN = 0x07; //send fifo address to read
    while(!_MI2C1IF || I2C1STATbits.TRSTAT);

    I2C1CONbits.RSEN = 1; //repeated start for reading several bytes
    while(I2C1CONbits.RSEN);

    _MI2C1IF = 0;
    I2C1TRN = 0xAF; //send read address
    while(!_MI2C1IF || I2C1STATbits.TRSTAT);

    for(int i = 0; i < 3; i++) {
        I2C1CONbits.RCEN = 1; //receive enable
        while(!I2C1STATbits.RBF); //wait for buffer to be full before reading it
        bytes |= ((long)I2C1RCV << (8 * (2 - i))); //shift byte and move it into bytes var for full 18 bit val
        
        if(i == 2) I2C1CONbits.ACKDT = 1; //send nack (done reading) after 3rd byte read 
        else I2C1CONbits.ACKDT = 0; //send ack
        I2C1CONbits.ACKEN = 1;
        while(I2C1CONbits.ACKEN);
    }

    I2C1CONbits.PEN = 1; //i2c stop
    while(I2C1CONbits.PEN);

    return bytes & 0x03FFFFUL; //keep only 18 bit light val
}

long fir_buffer[5] = {0, 0, 0, 0, 0};
long base_val = 0; 
long prev_pulse_height = 0;
long peak_max = 0;
long peak_min = 0;
long avg_p2p = 0;
int rising = 0;
int falling = 0;
long samples_since_last_beat = 0;
int cur_bpm = 0;
int bpm_history[5] = {0, 0, 0, 0, 0};
int bpm_index = 0;
int bpm_count = 0;

//low pass filter to smooth out noise
long lowPassFilter(long sample) {
    //shift vals
    fir_buffer[4] = fir_buffer[3];
    fir_buffer[3] = fir_buffer[2];
    fir_buffer[2] = fir_buffer[1];
    fir_buffer[1] = fir_buffer[0];
    fir_buffer[0] = sample;

    return (fir_buffer[0] + (fir_buffer[1] * 2) + (fir_buffer[2] * 3) + (fir_buffer[3] * 2) + fir_buffer[4]) / 9;
}


//returns median bpm to filter out outlying vals
int getMedianBPM(int *arr, int count) {
    int temp[5];

    for(int i = 0; i < count; i++) {
        temp[i] = arr[i];
    }
    
    //sort
    for(int i = 1; i < count; i++) {
        int val = temp[i];
        int j = i;
        while(j > 0 && temp[j - 1] > val) {
            temp[j] = temp[j - 1];
            j--;
        }
        temp[j] = val;
    }
    return temp[count / 2];
}

void resetState() {
    base_val = 0;
    prev_pulse_height = 0;
    peak_max = 0;
    peak_min = 0;
    avg_p2p = 0;
    rising = 0;
    falling = 0;
    samples_since_last_beat = 0;
    cur_bpm = 0;
    bpm_index = 0;
    bpm_count = 0;
    for(int i = 0; i < 5; i++) {
        fir_buffer[i] = 0;
    }
    for(int i = 0; i < 5; i++) {
        bpm_history[i] = 0;
    }
}

void initMAX30102() {
    resetState(); //reset vars

    i2c_write(0x09, 0x40); //reset
    while(i2c_read(0x09) & 0x40); //wait for reset complete

    i2c_write(0x08, 0x30); //enable rollover for fifo and set sample avg to 2
    i2c_write(0x0A, 0x47); //set 100 samples/sec, adc range = 8192nA, pulse width 411us
    i2c_write(0x0D, 0x24); //ir led current = ~7.2mA

    //enable multi-led mode, using ir for heartbeat for better readings
    i2c_write(0x09, 0x07);
    i2c_write(0x11, 0x02); //use ir led
}

int getBPM() {
    int write_ptr = i2c_read(0x04) & 0x1F; //read fifo write ptr
    int read_ptr = i2c_read(0x06) & 0x1F; //read fifo read ptr
    int num_samples = (write_ptr - read_ptr) & 0x1F; //find num samples unread

    while(num_samples > 0) { //while there are samples to read
        num_samples--;
        samples_since_last_beat++;
        long val = i2c_18_bit_light_value_read(); //get 18 bit light val

        if(val < 30000L) {
            //finger removed so reset
            resetState();
        }
        else {
            //create dc baseline
            if(base_val == 0) {
                base_val = val << 5;
            }
            else {
                base_val = base_val - (base_val >> 5) + val; //move exponential moving average
            }

            long cur_pulse_height = lowPassFilter(val - (base_val >> 5)); //remove dc baseline and filter ac

            //cross from neg to pos = end of beat
            if(prev_pulse_height < 0 && cur_pulse_height >= 0) {
                long p2p = peak_max - peak_min;
                unsigned long beat_interval_ms = samples_since_last_beat * 20; //convert to ms

                long min_valid_p2p = 0;
                if(avg_p2p > 160) {
                    min_valid_p2p = avg_p2p >> 1; //divide by 2
                }
                else {
                    min_valid_p2p = 80;
                }
                
                rising = 1;
                falling = 0;

                //heartbeat valid if >= 50% of avg_p2p, isnt super irregular bpm, and not too high pulse
                if(p2p >= min_valid_p2p && p2p < 20000L &&
                   beat_interval_ms >= 420 && beat_interval_ms <= 1400) {
                    int instant_bpm = 60000L / beat_interval_ms;

                    if(avg_p2p == 0) {
                        avg_p2p = p2p; //if no avg_p2p, init to p2p
                    }
                    else {
                        avg_p2p = (avg_p2p * 7 + p2p) >> 3; //move exponential moving average
                    }

                    bpm_history[bpm_index] = instant_bpm;
                    bpm_index = (bpm_index + 1) % 5;
                    if(bpm_count < 5) {
                        bpm_count++;
                    }

                    int med_bpm = getMedianBPM(bpm_history, bpm_count); //to avoid outlying bpm vals

                    if(cur_bpm == 0) {
                        cur_bpm = med_bpm; //if no cur_bpm, init to med_bpm
                    }
                    else {
                        int diff = med_bpm - cur_bpm;
                        
                        //cap the jump to 4, to avoid behaviors that arent heartbeat like
                        if(diff > 4) {
                            cur_bpm += 4;
                        }
                        else if(diff < -4) {
                            cur_bpm -= 4;
                        }
                        else {
                            cur_bpm = med_bpm;
                        }
                    }

                    samples_since_last_beat = 0;
                    peak_max = 0;
                }
                else if(beat_interval_ms > 1400) { //if too long time, lower avg_p2p reference because finger may have moved
                    samples_since_last_beat = 0;
                    peak_max = 0;
                    avg_p2p = (avg_p2p * 3) >> 2; //reduce by 25%
                }
            }

            //cross from pos to neg through 0
            if(prev_pulse_height > 0 && cur_pulse_height <= 0) {
                rising = 0;
                falling = 1;
                peak_min = 0;
            }

            if(rising && cur_pulse_height > peak_max) {
                peak_max = cur_pulse_height;
            }
            if(falling && cur_pulse_height < peak_min) {
                peak_min = cur_pulse_height;
            }

            //if signal takes too long to cross 0
            if(samples_since_last_beat > 80) {
                samples_since_last_beat = 0;
                peak_max = 0;
                peak_min = 0;
                avg_p2p = (avg_p2p * 3) >> 2; //reduce by 25% to detect lower pulses
            }

            prev_pulse_height = cur_pulse_height;
        }
    }

    return cur_bpm;
}