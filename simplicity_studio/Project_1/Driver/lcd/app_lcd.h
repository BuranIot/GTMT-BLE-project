/*
 * app_lcd.h
 *
 *  Sensor screen on the on-board memory LCD (ported from DOAN_CAU1).
 */

#ifndef APP_LCD_H_
#define APP_LCD_H_

#include <stdint.h>

/* Returns 0 if the LCD is ready; on error app_lcd_render() does nothing. */
int app_lcd_init(void);

/* nan = missing value (shown as "--"). */
void app_lcd_render(uint8_t dev_id, float t1, float h1, float t2, float h2, float az,
                    uint32_t period_ms);

#endif /* APP_LCD_H_ */
