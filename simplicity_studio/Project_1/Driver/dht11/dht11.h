#ifndef DHT11_H
#define DHT11_H

/* DHT11 (1 day, TIMER0 input capture) tren PC01 / EXP6. Chi dung tren board TH3.
 *
 * Ma tra ve:
 *    0  OK
 *   -1  timeout / thieu canh (rut day, khong phan hoi)
 *   -2  sai checksum
 *   -3  doc qua som (< 1 s tu lan doc truoc)
 */

int dht11_init(void);
int dht11_read(float *t_c, float *rh);

/* Chi de test: bat = 1 thi lam sai checksum (tra -2). */
void dht11_test_corrupt(int enable);

/* Diagnostic: falling edges seen in the last read (42 = full frame). */
int dht11_edges(void);

/* Diagnostic: time of bit i (0..39) in the last read, in us (~77 = 0, ~120 = 1). */
int dht11_bit_us(int i);

#endif
