/*
 * app_lcd.c
 *
 *  Sensor screen on the on-board memory LCD (ported from DOAN_CAU1):
 *  device id, AHT T1/H1, LSM6DS3 T2/Az or DHT11 T2/H2, sample period.
 *
 *  The LCD shares USART2 with the LSM6DS3 (sensor2 switches it to SPI mode 3),
 *  so every redraw puts USART2 back in mode 0 first with lcd_refresh().
 */
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#include "sl_board_control.h"
#include "Driver/glib/glib.h"
#include "Driver/glib/dmd.h"
#include "Driver/lcd/lcd.h"
#include "Driver/lcd/app_lcd.h"

static GLIB_Context_t glib_ctx;
static bool lcd_ready = false;

/* v with `dec` decimals without float printf ("--" if missing). */
static void fmt_fixed(char *out, size_t n, float v, int dec)
{
  if (isnan(v)) {
    snprintf(out, n, "--");
    return;
  }
  int scale = (dec == 1) ? 10 : 100;
  int x = (int)(v * scale + (v < 0 ? -0.5f : 0.5f));
  snprintf(out, n, (dec == 1) ? "%s%d.%01d" : "%s%d.%02d",
           x < 0 ? "-" : "", abs(x) / scale, abs(x) % scale);
}

int app_lcd_init(void)
{
  if (sl_board_enable_display() != SL_STATUS_OK
      || DMD_init(0) != DMD_OK
      || GLIB_contextInit(&glib_ctx) != GLIB_OK) {
    return -1;
  }
  glib_ctx.backgroundColor = White;
  glib_ctx.foregroundColor = Black;
  GLIB_setFont(&glib_ctx, (GLIB_Font_t *)&GLIB_FontNarrow6x8);
  GLIB_clear(&glib_ctx);
  DMD_updateDisplay();
  lcd_ready = true;
  return 0;
}

void app_lcd_render(uint8_t dev_id, float t1, float h1, float t2, float h2, float az,
                    uint32_t period_ms)
{
  if (!lcd_ready) {
    return;
  }
  const sl_memlcd_t *lcd = lcd_get();
  if (lcd == NULL || lcd_refresh(lcd) != SL_STATUS_OK) {   /* USART2 back to mode 0 */
    return;
  }

  char line[24], a[8], b[8];
  GLIB_clear(&glib_ctx);

  snprintf(line, sizeof line, "NODE: TH%u", dev_id);
  GLIB_drawStringOnLine(&glib_ctx, line, 0, GLIB_ALIGN_LEFT, 2, 2, true);

  fmt_fixed(a, sizeof a, t1, 1);
  fmt_fixed(b, sizeof b, h1, 1);
  snprintf(line, sizeof line, "T1:%sC H1:%s%%", a, b);
  GLIB_drawStringOnLine(&glib_ctx, line, 2, GLIB_ALIGN_LEFT, 2, 2, true);

  fmt_fixed(a, sizeof a, t2, 1);
  if (isnan(h2)) {                      /* LSM6DS3: temperature + Az */
    fmt_fixed(b, sizeof b, az, 2);
    snprintf(line, sizeof line, "T2:%sC Az:%sg", a, b);
  } else {                              /* DHT11: temperature + humidity */
    fmt_fixed(b, sizeof b, h2, 1);
    snprintf(line, sizeof line, "T2:%sC H2:%s%%", a, b);
  }
  GLIB_drawStringOnLine(&glib_ctx, line, 4, GLIB_ALIGN_LEFT, 2, 2, true);

  snprintf(line, sizeof line, "T_samp: %lums", (unsigned long)period_ms);
  GLIB_drawStringOnLine(&glib_ctx, line, 6, GLIB_ALIGN_LEFT, 2, 2, true);

  DMD_updateDisplay();
}
