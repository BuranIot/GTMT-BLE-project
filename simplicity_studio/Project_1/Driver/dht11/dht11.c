/* DHT11 qua 1 day - EFR32MG21 (emlib, Simplicity SDK 2025.6.3).
 *
 * Chan: PC01 (EXP_6), open-drain + pull-up (module DHT11 thuong da co dien tro keo len).
 * TIMER0 CC0 bat canh xuong (input capture) trong ngat, khong dem bang busy-wait,
 * nen ngat BLE chen vao khong lam sai bit (moc thoi gian do phan cung chot).
 *
 * Moi bit = thap 50 us + cao 26-28 us (bit 0) hoac 70 us (bit 1),
 * nen khoang cach 2 canh xuong lien tiep ~77 us (0) hoac ~120 us (1), nguong 100 us.
 */

#include "dht11.h"
#include "em_cmu.h"
#include "em_gpio.h"
#include "em_timer.h"
#include "sl_sleeptimer.h"
#include <math.h>
#include <stddef.h>
#include <stdint.h>

/* ---- CAU HINH CHAN VA NGOAI VI (sua tai day neu doi chan) -------------------- */
#define DHT_PORT          gpioPortC
#define DHT_PIN           1                 /* EXP_6 */
#define DHT_TIMER         TIMER0
#define DHT_TIMER_NUM     0
#define DHT_TIMER_CLK     cmuClock_TIMER0
#define DHT_TIMER_IRQn    TIMER0_IRQn
/* ------------------------------------------------------------------------------ */

#define DHT_START_LOW_MS  20u     /* DHT11 can >= 18 ms */
#define DHT_TIMEOUT_MS    10u     /* ca khung ~4-5 ms */
#define DHT_MIN_PERIOD_MS 1000u   /* DHT11: >= 1 s giua 2 lan doc */
#define DHT_BIT1_US       100u
#define DHT_EDGES         42      /* 1 canh phan hoi + 1 canh bat dau bit 0 + 40 bit */

static volatile uint32_t s_edges[DHT_EDGES];
static volatile uint8_t  s_n_edges;
static uint32_t s_ticks_per_us;
static uint32_t s_last_read_tick;
static int  s_have_read = 0;
static int  s_corrupt = 0;

void dht11_test_corrupt(int enable) { s_corrupt = enable; }

int dht11_edges(void) { return s_n_edges; }

int dht11_bit_us(int i)
{
  if (i < 0 || i >= 40 || s_n_edges < i + 3 || s_ticks_per_us == 0u) {
    return -1;
  }
  return (int)((s_edges[i + 2] - s_edges[i + 1]) / s_ticks_per_us);
}

void TIMER0_IRQHandler(void)
{
  TIMER_IntClear(DHT_TIMER, TIMER_IF_CC0);
  /* FIFO capture co 2 tang: lay het, phong khi ngat bi tre */
  while (!(DHT_TIMER->STATUS & TIMER_STATUS_ICFEMPTY0)) {
    uint32_t t = TIMER_CaptureGet(DHT_TIMER, 0);
    if (s_n_edges < DHT_EDGES) {
      s_edges[s_n_edges++] = t;
    }
  }
}

int dht11_init(void)
{
  CMU_ClockEnable(cmuClock_GPIO, true);
  CMU_ClockEnable(DHT_TIMER_CLK, true);

  /* Open-drain: DOUT=0 keo xuong, DOUT=1 tha ra (dien tro keo len). Input van doc duoc. */
  GPIO_PinModeSet(DHT_PORT, DHT_PIN, gpioModeWiredAndPullUp, 1);

  TIMER_Init_TypeDef init = TIMER_INIT_DEFAULT;
  init.enable = false;
  init.prescale = timerPrescale1;
  TIMER_Init(DHT_TIMER, &init);
  /* TOP resets to 0xFFFF (wrap every 819 us at 80 MHz): use the full 32 bits so
   * the edge-time subtraction in decode() stays correct. */
  TIMER_TopSet(DHT_TIMER, TIMER_MaxCount(DHT_TIMER));

  TIMER_InitCC_TypeDef cc = TIMER_INITCC_DEFAULT;
  cc.mode = timerCCModeCapture;
  cc.edge = timerEdgeFalling;
  cc.eventCtrl = timerEventEveryEdge;
  TIMER_InitCC(DHT_TIMER, 0, &cc);

  GPIO->TIMERROUTE[DHT_TIMER_NUM].CC0ROUTE =
    ((uint32_t)DHT_PORT << _GPIO_TIMER_CC0ROUTE_PORT_SHIFT)
    | ((uint32_t)DHT_PIN << _GPIO_TIMER_CC0ROUTE_PIN_SHIFT);
  /* Chi dung CC0 lam input: khong bat CC0PEN (CC0PEN = xuat ra chan) */

  s_ticks_per_us = CMU_ClockFreqGet(DHT_TIMER_CLK) / 1000000u;
  if (s_ticks_per_us == 0u) {
    return -1;
  }

  NVIC_ClearPendingIRQ(DHT_TIMER_IRQn);
  NVIC_EnableIRQ(DHT_TIMER_IRQn);

  sl_sleeptimer_delay_millisecond(1000);      /* DHT11 can ~1 s on dinh sau cap nguon */
  return 0;
}

/* 5 byte tu 42 moc thoi gian; tra 0, -1 (thieu canh) hoac -2 (checksum). */
static int decode(uint8_t b[5])
{
  if (s_n_edges < DHT_EDGES) {
    return -1;
  }
  uint32_t th = DHT_BIT1_US * s_ticks_per_us;
  for (int i = 0; i < 40; i++) {
    uint32_t dt = s_edges[i + 2] - s_edges[i + 1];   /* tinh dung ca khi TIMER tran */
    b[i / 8] = (uint8_t)((b[i / 8] << 1) | (dt > th ? 1u : 0u));
  }
  if (s_corrupt) {
    b[0] ^= 0x01u;
  }
  return (uint8_t)(b[0] + b[1] + b[2] + b[3]) == b[4] ? 0 : -2;
}

int dht11_read(float *t_c, float *rh)
{
  uint32_t now = sl_sleeptimer_get_tick_count();
  if (s_have_read
      && sl_sleeptimer_tick_to_ms(now - s_last_read_tick) < DHT_MIN_PERIOD_MS) {
    return -3;
  }
  s_have_read = 1;
  s_last_read_tick = now;

  /* Start: keo xuong >= 18 ms roi tha */
  GPIO_PinOutClear(DHT_PORT, DHT_PIN);
  sl_sleeptimer_delay_millisecond(DHT_START_LOW_MS);

  s_n_edges = 0;
  while (!(DHT_TIMER->STATUS & TIMER_STATUS_ICFEMPTY0)) {   /* bo canh cu (canh minh keo xuong) */
    (void)TIMER_CaptureGet(DHT_TIMER, 0);
  }
  TIMER_IntClear(DHT_TIMER, TIMER_IF_CC0);
  TIMER_IntEnable(DHT_TIMER, TIMER_IEN_CC0);
  TIMER_Enable(DHT_TIMER, true);
  GPIO_PinOutSet(DHT_PORT, DHT_PIN);

  /* Cho du canh hoac het gio (khong treo khi rut day) */
  uint32_t t0 = sl_sleeptimer_get_tick_count();
  while (s_n_edges < DHT_EDGES
         && sl_sleeptimer_tick_to_ms(sl_sleeptimer_get_tick_count() - t0) < DHT_TIMEOUT_MS) {
  }

  TIMER_IntDisable(DHT_TIMER, TIMER_IEN_CC0);
  TIMER_Enable(DHT_TIMER, false);

  uint8_t b[5] = { 0 };
  int r = decode(b);
  if (r != 0) {
    return r;
  }

  /* DHT11: byte nguyen + byte thap phan; bit 7 cua byte thap phan T = so am */
  if (rh != NULL) {
    *rh = (float)b[0] + (float)b[1] * 0.1f;
  }
  if (t_c != NULL) {
    float t = (float)b[2] + (float)(b[3] & 0x7Fu) * 0.1f;
    *t_c = (b[3] & 0x80u) ? -t : t;
  }
  return 0;
}
