/***************************************************************************//**
 * @file
 * @brief Core application logic.
 *******************************************************************************
 * # License
 * <b>Copyright 2024 Silicon Laboratories Inc. www.silabs.com</b>
 *******************************************************************************
 *
 * SPDX-License-Identifier: Zlib
 *
 * The licensor of this software is Silicon Laboratories Inc.
 *
 * This software is provided 'as-is', without any express or implied
 * warranty. In no event will the authors be held liable for any damages
 * arising from the use of this software.
 *
 * Permission is granted to anyone to use this software for any purpose,
 * including commercial applications, and to alter it and redistribute it
 * freely, subject to the following restrictions:
 *
 * 1. The origin of this software must not be misrepresented; you must not
 *    claim that you wrote the original software. If you use this software
 *    in a product, an acknowledgment in the product documentation would be
 *    appreciated but is not required.
 * 2. Altered source versions must be plainly marked as such, and must not be
 *    misrepresented as being the original software.
 * 3. This notice may not be removed or altered from any source distribution.
 *
 ******************************************************************************/
#include "sl_bt_api.h"
#include "sl_main_init.h"
#include "app_assert.h"
#include "app.h"
#include "Driver/uart/uart.h"
#include "Driver/sensor1/sensor1.h"
#include "Driver/sensor2/sensor2.h"
#include "Driver/dht11/dht11.h"
#include "Driver/i2c/i2c.h"
#include "Driver/ble_adv/custom_adv.h"
#include "Driver/lcd/app_lcd.h"
#include "app_config.h"
#include "sl_sleeptimer.h"
#include "sl_power_manager.h"
#include "em_gpio.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define HB_PERIOD_MS    1000   // $HB every 1 s (PC reconnects after 3 s without one)
// ===== Board to build: set to 1, 2 or 3 before building each board's firmware =====
//   TH1: AHT30 (I2C, sensor 1) + LSM6DS3 (SPI, sensor 2)
//   TH2: AHT30 (I2C, sensor 1)
//   TH3: DHT11 (1-wire on PC01/EXP6, sensor 2)
// The device id is fixed by this number ($SET,DEVID only lasts until the next reset).
#define BOARD_ID 1

#if BOARD_ID == 1
#define HAS_AHT     1
#define HAS_LSM6DS3 1
#define HAS_DHT11   0
#elif BOARD_ID == 2
#define HAS_AHT     1
#define HAS_LSM6DS3 0
#define HAS_DHT11   0
#elif BOARD_ID == 3
#define HAS_AHT     0
#define HAS_LSM6DS3 0
#define HAS_DHT11   1   // uses PC01, the LSM6DS3 MISO pin: never both on one board
#else
#error "BOARD_ID must be 1, 2 or 3"
#endif

// The advertising set handle allocated from Bluetooth stack.
static uint8_t advertising_set_handle = 0xff;

static sl_sleeptimer_timer_handle_t tick_timer;
static volatile bool tick_due = false;
// Settings changed by $SET from the PC (ranges: HuongDan/00_GIAO_UOC_CHUNG.md section 3).
static uint32_t period_ms = 2000;   // $DATA period (rounded up to whole HB ticks)
static uint8_t  dev_id = BOARD_ID;
static uint8_t  filter_mode = 0;    // 0 none, 1 moving average, 2 median
static uint8_t  fields = 0x0F;      // bit0 t1, bit1 h1, bit2 t2, bit3 h2
static uint32_t adv_int_ms = 100;
static int      tx_cal = -59;       // RSSI at 1 m, for the phone app

#define FILT_N 5                    // filter window (samples)
static float   hist[4][FILT_N];
static uint8_t hist_n[4], hist_i[4];

static char    rx_line[64];
static uint8_t rx_len;
static bool    rx_overflow;
static uint32_t elapsed_ms = 0;
static uint32_t seq = 0;
#if HAS_AHT
static int s1_start_r = -1;         // result of the last sensor1_start()
#endif
volatile int s1_last_r = 99;        // last sensor1 result, read it with the debugger

// Runs in interrupt context: only set a flag and wake the main loop.
static void tick_cb(sl_sleeptimer_timer_handle_t *h, void *data)
{
  (void)h;
  (void)data;
  tick_due = true;
  app_proceed();
}

// Value with 2 decimals without float printf ("nan" if missing).
static void fmt_x100(char *out, size_t n, float v)
{
  if (isnan(v)) {
    snprintf(out, n, "nan");
    return;
  }
  int x = (int)(v * 100.0f + (v < 0 ? -0.5f : 0.5f));
  snprintf(out, n, "%s%d.%02d", x < 0 ? "-" : "", abs(x) / 100, abs(x) % 100);
}

// Send "$BODY*CS\n", CS = XOR of every byte of BODY.
static void send_frame(const char *body)
{
  char buf[128];
  uint8_t cs = 0;
  for (const char *c = body; *c; c++) {
    cs ^= (uint8_t)*c;
  }
  snprintf(buf, sizeof buf, "$%s*%02X\n", body, cs);
  uart_send_string(buf);
}

// Keep the last FILT_N good samples of a channel, return the filtered value.
// nan is not stored, so one failed read does not poison the window.
static float filter_value(int ch, float v)
{
  if (isnan(v)) {
    return v;
  }
  hist[ch][hist_i[ch]] = v;
  hist_i[ch] = (uint8_t)((hist_i[ch] + 1) % FILT_N);
  if (hist_n[ch] < FILT_N) {
    hist_n[ch]++;
  }
  if (filter_mode == 0) {
    return v;
  }

  int n = hist_n[ch];
  float w[FILT_N];
  memcpy(w, hist[ch], sizeof w);    // order does not matter for mean/median
  if (filter_mode == 1) {
    float sum = 0;
    for (int i = 0; i < n; i++) {
      sum += w[i];
    }
    return sum / n;
  }
  for (int i = 1; i < n; i++) {     // insertion sort, n <= 5
    float x = w[i];
    int j = i - 1;
    while (j >= 0 && w[j] > x) {
      w[j + 1] = w[j];
      j--;
    }
    w[j + 1] = x;
  }
  return (n & 1) ? w[n / 2] : (w[n / 2 - 1] + w[n / 2]) / 2.0f;
}

// Put the latest values into the advertising packet (spec section 4).
// The set keeps the data, so restarting advertising later reuses it.
static void set_adv_data(float t1, float h1, float t2, float h2, float ax, float ay, float az)
{
  if (advertising_set_handle == 0xff) {
    return;
  }
  th_adv_values_t v = { dev_id, (uint16_t)seq, t1, h1, t2, h2, ax, ay, az, (int8_t)tx_cal };
  uint8_t pkt[TH_ADV_MAX_LEN];
  uint8_t len = th_adv_build(pkt, &v);
  sl_status_t sc = sl_bt_legacy_advertiser_set_data(advertising_set_handle,
                                                    sl_bt_advertiser_advertising_data_packet,
                                                    len, pkt);
  app_assert_status(sc);
}

// Name "TH<dev_id>" goes in the scan response (no room left in the advertising data).
static void set_scan_rsp_name(void)
{
  if (advertising_set_handle == 0xff) {
    return;
  }
  uint8_t pkt[TH_ADV_MAX_LEN];
  uint8_t len = th_adv_build_name(pkt, dev_id);
  sl_status_t sc = sl_bt_legacy_advertiser_set_data(advertising_set_handle,
                                                    sl_bt_advertiser_scan_response_packet,
                                                    len, pkt);
  app_assert_status(sc);
}

static void apply_adv_interval(void)
{
  if (advertising_set_handle == 0xff) {
    return;                         // not booted yet: the boot event uses adv_int_ms
  }
  uint32_t units = adv_int_ms * 8u / 5u;   // 0.625 ms units
  sl_bt_advertiser_stop(advertising_set_handle);
  sl_bt_advertiser_set_timing(advertising_set_handle, units, units, 0, 0);
  sl_bt_legacy_advertiser_start(advertising_set_handle, sl_bt_legacy_advertiser_connectable);
}

// One received line "$BODY*CS" -> ACK / NAK / CFG. Lines not starting with '$' are ignored.
static void handle_line(char *line)
{
  char *star = strrchr(line, '*');
  if (line[0] != '$' || star == NULL) {
    return;
  }
  *star = '\0';
  const char *body = line + 1;
  const char *cs_txt = star + 1;

  uint8_t cs = 0;
  for (const char *c = body; *c; c++) {
    cs ^= (uint8_t)*c;
  }
  char *end;
  unsigned long got = strtoul(cs_txt, &end, 16);
  if (strlen(cs_txt) != 2 || *end != '\0' || got != cs) {
    send_frame("NAK,CRC");
    return;
  }

  if (strcmp(body, "GET") == 0) {
    char cfg[64];
    snprintf(cfg, sizeof cfg, "CFG,%u,%lu,%u,%lu,%d", dev_id, (unsigned long)period_ms,
             filter_mode, (unsigned long)adv_int_ms, tx_cal);
    send_frame(cfg);
    return;
  }

  char key[8], extra;
  long v;
  if (sscanf(body, "SET,%7[A-Z],%ld%c", key, &v, &extra) != 2) {   // extra: reject trailing junk
    send_frame("NAK,ARG");
    return;
  }
  if (strcmp(key, "PERIOD") == 0 && v >= 2000 && v <= 3600000) {
    period_ms = (uint32_t)v;
    elapsed_ms = 0;
  } else if (strcmp(key, "FILTER") == 0 && v >= 0 && v <= 2) {
    filter_mode = (uint8_t)v;
  } else if (strcmp(key, "FIELDS") == 0 && v >= 0 && v <= 15) {
    fields = (uint8_t)v;
  } else if (strcmp(key, "ADVINT") == 0 && v >= 20 && v <= 10000) {
    adv_int_ms = (uint32_t)v;
    apply_adv_interval();
  } else if (strcmp(key, "DEVID") == 0 && v >= 1 && v <= 255) {
    dev_id = (uint8_t)v;
    set_scan_rsp_name();
  } else if (strcmp(key, "TXCAL") == 0 && v >= -100 && v <= 0) {
    tx_cal = (int)v;
  } else {
    send_frame("NAK,ARG");
    return;
  }
  // Keep the setting across resets (NVM3).
  g_app_cfg = (app_config_t){ period_ms, filter_mode, fields, adv_int_ms, dev_id, (int8_t)tx_cal };
  (void)app_config_save();
  send_frame("ACK,SET");
}

// Drain the UART RX buffer into lines.
static void poll_rx(void)
{
  while (uart_recv_ready()) {
    char c = (char)uart_recv_byte();
    if (c == '\n') {
      rx_line[rx_len] = '\0';
      if (!rx_overflow) {
        handle_line(rx_line);
      }
      rx_len = 0;
      rx_overflow = false;
    } else if (c != '\r') {
      if (rx_len < sizeof rx_line - 1) {
        rx_line[rx_len++] = c;
      } else {
        rx_overflow = true;         // too long: drop the whole line
      }
    }
  }
}

// RX interrupt saw a full line: wake the main loop.
void uart_rx_line_hook(void)
{
  app_proceed();
}

static void send_data(float t1, float h1, float t2, float h2, float ax, float ay, float az)
{
  float v[4] = { t1, h1, t2, h2 };
  for (int i = 0; i < 4; i++) {
    v[i] = filter_value(i, v[i]);
    if (!(fields & (1u << i))) {
      v[i] = NAN;                   // field turned off by $SET,FIELDS
    }
  }
  t1 = v[0]; h1 = v[1]; t2 = v[2]; h2 = v[3];

  // Spec fields, then the optional accel ax,ay,az in g (nan without an LSM6DS3).
  char body[120], a[12], b[12], c[12], d[12], x[12], y[12], z[12];
  fmt_x100(a, sizeof a, t1);
  fmt_x100(b, sizeof b, h1);
  fmt_x100(c, sizeof c, t2);
  fmt_x100(d, sizeof d, h2);
  fmt_x100(x, sizeof x, ax);
  fmt_x100(y, sizeof y, ay);
  fmt_x100(z, sizeof z, az);
  snprintf(body, sizeof body, "DATA,%u,%lu,%s,%s,%s,%s,%lu,%s,%s,%s",
           dev_id, (unsigned long)++seq, a, b, c, d, (unsigned long)period_ms, x, y, z);
  send_frame(body);
  set_adv_data(t1, h1, t2, h2, ax, ay, az);
  app_lcd_render(dev_id, t1, h1, t2, h2, az, period_ms);
}

// Wiring diagnostics, printed once at boot as plain text (the PC app ignores these lines).
// Set to 0 once the sensors work.
#define DIAG_AT_BOOT 1
static void diag_buses(void)
{
  char line[160];
  snprintf(line, sizeof line, "\r\n=== CHAN DOAN BUS (TH%u) ===\r\n", (unsigned)BOARD_ID);
  uart_send_string(line);

#if HAS_AHT
  i2c_init();
  // I2C idle: both lines must read 1 (pull-ups). 0 = shorted to GND or sensor unpowered.
  int scl = (int)GPIO_PinInGet(gpioPortB, 0);
  int sda = (int)GPIO_PinInGet(gpioPortB, 1);
  snprintf(line, sizeof line, "I2C idle: SCL(PB00/EXP7)=%d SDA(PB01/EXP9)=%d %s\r\n", scl, sda,
           (scl && sda) ? "OK" : "<- bi keo xuong GND / sensor mat nguon");
  uart_send_string(line);

  if (scl && sda) {
    int found = 0;
    for (uint8_t a = 0x08; a <= 0x77; a++) {
      uint8_t b;
      if (i2c_read(a, &b, 1) == i2cTransferDone) {
        snprintf(line, sizeof line, "I2C: thiet bi tai 0x%02X%s\r\n", a, a == 0x38 ? " (AHT20/AHT30)" : "");
        uart_send_string(line);
        found++;
      }
    }
    if (found == 0) {
      uart_send_string("I2C: khong co thiet bi nao tra ACK (kiem tra nguon, SCL/SDA dao, day dut)\r\n");
    }
  }
#endif

#if HAS_LSM6DS3
  // LSM6DS3 over SPI: raw WHO_AM_I (0x69 LSM6DS3, 0x6A LSM6DS3TR-C, 0xFF nothing on MISO).
  uint8_t who = 0;
  int r = sensor2_who_am_i_raw(&who);
  snprintf(line, sizeof line, "LSM6DS3 WHO_AM_I: r=%d raw=0x%02X %s\r\n", r, who,
           (r == 0 && lsm6ds3_who_am_i_ok(who)) ? "OK" : "<- kiem tra nguon, SDO->EXP6, CS->EXP11");
  uart_send_string(line);
#endif
#if HAS_DHT11
  // One test read. r: 0 OK, -1 missing edges, -2 checksum. edges 0 = no answer at all.
  (void)dht11_init();
  int idle = (int)GPIO_PinInGet(gpioPortC, 1);
  float t = NAN, h = NAN;
  int r = dht11_read(&t, &h);
  int edges = dht11_edges();
  char ts[12], hs[12];
  fmt_x100(ts, sizeof ts, t);
  fmt_x100(hs, sizeof hs, h);
  snprintf(line, sizeof line, "DHT11 PC01/EXP6: idle=%d r=%d edges=%d/42 T=%s H=%s %s\r\n",
           idle, r, edges, ts, hs,
           r == 0 ? "OK"
           : !idle ? "<- DATA bi keo xuong (sai chan / chap GND)"
           : edges == 0 ? "<- khong phan hoi: nguon 3V3, DATA->EXP6"
           : "<- thieu canh/sai checksum: them tro 4.7k DATA->3V3, day ngan");
  uart_send_string(line);
  if (r != 0 && edges > 2) {   // bit times in us: ~77 = 0, ~120 = 1, threshold 100
    for (int i = 0; i < 40; i += 10) {
      int n = snprintf(line, sizeof line, "  bit %2d-%2d us:", i, i + 9);
      for (int k = i; k < i + 10; k++) {
        n += snprintf(line + n, sizeof line - (size_t)n, " %d", dht11_bit_us(k));
      }
      snprintf(line + n, sizeof line - (size_t)n, "\r\n");
      uart_send_string(line);
    }
  }
#endif
  uart_send_string("=====================\r\n\r\n");
}

// Application Init.
void app_init(void)
{
  // USART0 stops in EM2, so stay in EM1 or PC commands are lost.
  sl_power_manager_add_em_requirement(SL_POWER_MANAGER_EM1);
  uart_init(115200, 8, 'N', 2, 16);   // 115200 8N1 (stop bits in halves), 16x oversampling
#if DIAG_AT_BOOT
  diag_buses();
#endif

  // Settings saved by $SET (defaults on first boot or if NVM3 fails).
  (void)app_config_init();
  period_ms   = g_app_cfg.sample_period_ms;
  filter_mode = g_app_cfg.filter_mode;
  fields      = g_app_cfg.fields_mask;
  adv_int_ms  = g_app_cfg.adv_interval_ms;
  dev_id      = BOARD_ID;   // fixed by the build, not by NVM3
  tx_cal      = g_app_cfg.tx_power_1m;

  // On-board LCD shares USART2 with the LSM6DS3: see Driver/lcd/app_lcd.c.
  if (app_lcd_init() != 0) {
    uart_send_string("LCD init failed\r\n");
  }

  // Init errors show up later as nan in $DATA; no free-text lines (the PC drops them as bad frames).
#if HAS_AHT
  (void)sensor1_init();
  // AHT20/AHT30 needs 80 ms per measurement: start now, read on a later tick, start again.
  s1_start_r = sensor1_start();
#endif
#if HAS_LSM6DS3
  (void)sensor2_init();
#endif
#if HAS_DHT11 && !DIAG_AT_BOOT
  (void)dht11_init();   // otherwise already done by diag_buses()
#endif

  sl_sleeptimer_start_periodic_timer_ms(&tick_timer, HB_PERIOD_MS, tick_cb, NULL, 0, 0);
}

// Application Process Action.
void app_process_action(void)
{
  if (app_is_process_required()) {
    poll_rx();
    if (tick_due) {
      tick_due = false;
      send_frame("HB");

      elapsed_ms += HB_PERIOD_MS;
      if (elapsed_ms >= period_ms) {
        elapsed_ms = 0;
        float t1 = NAN, h1 = NAN, t2 = NAN, h2 = NAN;   // missing sensor = nan
        float ax = NAN, ay = NAN, az = NAN;

#if HAS_AHT
        s1_last_r = (s1_start_r != 0) ? s1_start_r : sensor1_read(&t1, &h1);
        if (s1_last_r != 0) {
          t1 = h1 = NAN;
        }
        s1_start_r = sensor1_start();
#endif
#if HAS_DHT11
        if (dht11_read(&t2, &h2) != 0) {
          t2 = h2 = NAN;
        }
#endif
#if HAS_LSM6DS3   // no humidity: h2 stays nan
        lsm6ds3_imu_t imu;
        if (sensor2_read_imu(&imu) == 0) {
          t2 = imu.temp_c;
          ax = imu.ax_g;
          ay = imu.ay_g;
          az = imu.az_g;
        }
#endif
        send_data(t1, h1, t2, h2, ax, ay, az);
      }
    }
  }
}

/**************************************************************************//**
 * Bluetooth stack event handler.
 * This overrides the default weak implementation.
 *
 * @param[in] evt Event coming from the Bluetooth stack.
 *****************************************************************************/
void sl_bt_on_event(sl_bt_msg_t *evt)
{
  sl_status_t sc;

  switch (SL_BT_MSG_ID(evt->header)) {
    // -------------------------------
    // This event indicates the device has started and the radio is ready.
    // Do not call any stack command before receiving this boot event!
    case sl_bt_evt_system_boot_id:
      // Create an advertising set.
      sc = sl_bt_advertiser_create_set(&advertising_set_handle);
      app_assert_status(sc);

      // Fixed TX power (0.1 dBm units) so TXCAL stays valid for RSSI positioning (Câu 2).
      int16_t tx_set;
      sc = sl_bt_advertiser_set_tx_power(advertising_set_handle, 0, &tx_set);
      app_assert_status(sc);

      // Our own packet (sensor data + name TH<n> in the scan response); no measurement yet.
      set_adv_data(NAN, NAN, NAN, NAN, NAN, NAN, NAN);
      set_scan_rsp_name();

      // Advertising interval from $SET,ADVINT (default 100 ms).
      sc = sl_bt_advertiser_set_timing(
        advertising_set_handle,
        adv_int_ms * 8u / 5u, // min. adv. interval (0.625 ms units), $SET,ADVINT
        adv_int_ms * 8u / 5u, // max. adv. interval
        0,   // adv. duration
        0);  // max. num. adv. events
      app_assert_status(sc);
      // Start advertising and enable connections.
      sc = sl_bt_legacy_advertiser_start(advertising_set_handle,
                                         sl_bt_legacy_advertiser_connectable);
      app_assert_status(sc);
      break;

    // -------------------------------
    // This event indicates that a new connection was opened.
    case sl_bt_evt_connection_opened_id:
      break;

    // -------------------------------
    // This event indicates that a connection was closed.
    case sl_bt_evt_connection_closed_id:
      // Restart advertising after client has disconnected (keeps the last data set).
      sc = sl_bt_legacy_advertiser_start(advertising_set_handle,
                                         sl_bt_legacy_advertiser_connectable);
      app_assert_status(sc);
      break;

    ///////////////////////////////////////////////////////////////////////////
    // Add additional event handlers here as your application requires!      //
    ///////////////////////////////////////////////////////////////////////////

    // -------------------------------
    // Default event handler.
    default:
      break;
  }
}
