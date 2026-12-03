#ifndef LCD_H
#define	LCD_H
#include <xc.h> // include processor files - each processor file is guarded.  



 //function definitions
void lcd_init(void);


void lcd_cmd(char cmd2Send); // LCD cmd send


void lcd_setCursor(char x, char y); // Set DDRram addres position to move cursor


void lcd_printChar(char char2Send); // Print Character

void configI2C(void); // congigure the I2C bus for LCD

void delayMs(int ms); // delay function

void lcd_printStr(const char *str); //print function for the LCD, passes start of string.


#ifdef	__cplusplus
}
#endif
#endif
