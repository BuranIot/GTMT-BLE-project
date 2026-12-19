#ifndef CUSTOM_ADV_H
#define CUSTOM_ADV_H

#include <stdint.h>

/* BLE legacy advertising packet (HuongDan/00_GIAO_UOC_CHUNG.md section 4):
 *   [Flags]  02 01 06
 *   [Manuf]  17 FF + company FFFF + 20 byte payload, little-endian:
 *            ver 1 | dev_id | seq u16 | t1*100 i16 | h1*100 u16 |
 *            t2*100 i16 | h2*100 u16 | ax,ay,az mg i16 | txpow_1m i8 | status
 * Scan response: [Name] len 09 "TH<dev_id>" (no room left in the advertising data).
 * Missing value (nan): 0x7FFF (t, accel) / 0xFFFF (h).
 * status bit0 = sensor 1 has a value, bit1 = sensor 2 has a value.
 */

#define TH_ADV_MAX_LEN 31

typedef struct {
  uint8_t  dev_id;
  uint16_t seq;
  float    t1, h1, t2, h2;   // nan = missing
  float    ax, ay, az;       // g, nan = missing
  int8_t   txcal;            // RSSI at 1 m
} th_adv_values_t;

/* Fill out[] with the whole advertising payload, return its length (<= 31). */
uint8_t th_adv_build(uint8_t out[TH_ADV_MAX_LEN], const th_adv_values_t *v);

/* Fill out[] with the scan response (device name), return its length. */
uint8_t th_adv_build_name(uint8_t out[TH_ADV_MAX_LEN], uint8_t dev_id);

#endif
