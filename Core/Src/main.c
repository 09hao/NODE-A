/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    main.c
  * @brief   Node A - LoRa SX1278 TX/RX (JSON payload + CRC16-CCITT + ACK + Replay)
  *
  *  UPDATE (TX scheduling): "LECH PHA + JITTER" dung chuan
  *  - Chu ky gui: 4 giay
  *  - Dong bo theo RTC (DS3231) neu co:
  *      + SLOT 4s: (sec_of_day % 4 == TX_SLOT_SEC)
  *      + Node A: TX_SLOT_SEC = 0
  *      + Node B: TX_SLOT_SEC = 2  (de lech pha 2s)
  *      + Co jitter 0..TX_JITTER_MS de tranh trung tuyen khi reset
  *      + Co MIN_GAP de tranh gui 2 lan sat nhau neu goi bi tre
  *  - Neu RTC loi: fallback theo HAL_GetTick() (van co jitter)
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include "spi.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"
#include "i2c.h"

/* USER CODE BEGIN Includes */
#include "LoRa.h"
#include "usbd_cdc_if.h"
#include "usbd_cdc.h"
extern USBD_HandleTypeDef hUsbDeviceFS;

#include "st7789.h"
#include "W25Qxx.h"
#include "DHT.h"
#include <string.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdarg.h>
/* USER CODE END Includes */

void SystemClock_Config(void);
void Error_Handler(void);

static void lcd_print20(uint8_t row, const char *s);

/* ---------------- SX1278 registers / defines ------------------------------ */
#ifndef RegFifo
#define RegFifo              0x00
#endif
#ifndef RegOpMode
#define RegOpMode            0x01
#endif
#ifndef RegFifoAddrPtr
#define RegFifoAddrPtr       0x0D
#endif
#ifndef RegFifoTxBaseAddr
#define RegFifoTxBaseAddr    0x0E
#endif
#ifndef RegFifoRxBaseAddr
#define RegFifoRxBaseAddr    0x0F
#endif
#ifndef RegFifoRxCurrentAddr
#define RegFifoRxCurrentAddr 0x10
#endif
#ifndef RegIrqFlagsMask
#define RegIrqFlagsMask      0x11
#endif
#ifndef RegIrqFlags
#define RegIrqFlags          0x12
#endif
#ifndef RegRxNbBytes
#define RegRxNbBytes         0x13
#endif
#ifndef RegPayloadLength
#define RegPayloadLength     0x22
#endif
#ifndef RegDioMapping1
#define RegDioMapping1       0x40
#endif
#ifndef RegVersion
#define RegVersion           0x42
#endif
#ifndef RegModemConfig2
#define RegModemConfig2        0x1E
#endif
#ifndef RegSymbTimeoutLsb
#define RegSymbTimeoutLsb      0x1F
#endif

#define LORA_MODE_SLEEP      0x00
#define LORA_MODE_STDBY      0x01
#define LORA_MODE_TX         0x03
#define LORA_MODE_RXSINGLE   0x06

#define LORA_IRQ_TXDONE        0x08
#define LORA_IRQ_RXDONE        0x40
#define LORA_IRQ_PAYLOADCRCERR 0x20
#define LORA_IRQ_RXTIMEOUT     0x80

/* ---------------- Layout “LCD 20x11” trên TFT ----------------------------- */
#define LCD_COLS        20
#define LCD_ROWS        11
#define LCD_FONT_SCALE  2
#define LCD_CHAR_H      (8 * LCD_FONT_SCALE)

/* ---- Mapping dòng TFT ---- */
#define TFT_ROW_1_TITLE     0
#define TFT_ROW_2_BLANK     1
#define TFT_ROW_3_RTC       2
#define TFT_ROW_4_BLANK     3
#define TFT_ROW_5_PZEM_UI   4
#define TFT_ROW_6_PZEM_P    5
#define TFT_ROW_7_BLANK     6
#define TFT_ROW_8_BLANK     7
#define TFT_ROW_9_DHT       8
#define TFT_ROW_10_BLANK    9
#define TFT_ROW_11_STATUS   10

/* ---------------- Log W25Q32 ---------------------------------------------- */
#define FLASH_LOG_BASE_ADDR   0x00000000u
#define FLASH_LOG_MAX_ADDR    (FLASH_LOG_BASE_ADDR + 16*W25Q_SECTOR_SIZE)

/* ============================ USB CDC debug (ring-buffer) ================= */
#define CDC_RING_SZ      2048u
#define CDC_CHUNK_SZ     128u

static uint8_t  cdc_ring[CDC_RING_SZ];
static volatile uint16_t cdc_w = 0;
static volatile uint16_t cdc_r = 0;
static uint8_t  cdc_chunk[CDC_CHUNK_SZ];

static uint16_t cdc_ring_count(void)
{
  uint16_t w = cdc_w, r = cdc_r;
  return (w >= r) ? (w - r) : (uint16_t)(CDC_RING_SZ - r + w);
}
static uint16_t cdc_ring_free(void)
{
  return (uint16_t)(CDC_RING_SZ - 1u - cdc_ring_count());
}
static void cdc_ring_write(const uint8_t *data, uint16_t len)
{
  if (!data || len == 0) return;
  uint16_t free = cdc_ring_free();
  if (len > free) len = free;
  if (len == 0) return;

  while (len--) {
    cdc_ring[cdc_w] = *data++;
    cdc_w++;
    if (cdc_w >= CDC_RING_SZ) cdc_w = 0;
  }
}
static uint8_t cdc_ready(void)
{
  return (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED);
}
static uint8_t cdc_tx_busy(void)
{
  if (!cdc_ready()) return 1;
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceFS.pClassData;
  if (!hcdc) return 1;
  return (hcdc->TxState != 0);
}
static void cdc_poll(void)
{
  if (!cdc_ready()) return;
  if (cdc_tx_busy()) return;

  uint16_t cnt = cdc_ring_count();
  if (cnt == 0) return;

  uint16_t n = (cnt > CDC_CHUNK_SZ) ? CDC_CHUNK_SZ : cnt;

  for (uint16_t i = 0; i < n; i++) {
    cdc_chunk[i] = cdc_ring[cdc_r];
    cdc_r++;
    if (cdc_r >= CDC_RING_SZ) cdc_r = 0;
  }

  if (CDC_Transmit_FS(cdc_chunk, n) != USBD_OK) {
    while (n--) {
      if (cdc_r == 0) cdc_r = CDC_RING_SZ - 1;
      else cdc_r--;
    }
  }
}
static void cdc_print(const char *s)
{
  if (!s) return;
  cdc_ring_write((const uint8_t*)s, (uint16_t)strlen(s));
}
static void cdc_printf(const char *fmt, ...)
{
  char buf[420];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  if (n <= 0) return;
  if (n >= (int)sizeof(buf)) n = (int)sizeof(buf) - 1;
  cdc_ring_write((const uint8_t*)buf, (uint16_t)n);
}

/* ============================ DS3231 (I2C2) =============================== */
extern I2C_HandleTypeDef hi2c2;

#define DS3231_ADDR_7BIT      0x68
#define DS3231_ADDR           (DS3231_ADDR_7BIT << 1)
#define DS3231_REG_TIME       0x00
#define DS3231_REG_STATUS     0x0F

#define DS3231_FORCE_SET_TIME       0
#define DS3231_DEFAULT_YEAR         2025
#define DS3231_DEFAULT_MONTH        12
#define DS3231_DEFAULT_DAY          20
#define DS3231_DEFAULT_HOUR         16
#define DS3231_DEFAULT_MIN          38
#define DS3231_DEFAULT_SEC          50

typedef struct {
  uint16_t year;
  uint8_t  month;
  uint8_t  day;
  uint8_t  hour;
  uint8_t  min;
  uint8_t  sec;
} DS3231_DateTime_t;

static DS3231_DateTime_t g_rtc_now;
static volatile uint8_t  g_rtc_ok = 0;

static uint8_t bcd2bin(uint8_t v) { return (uint8_t)(((v >> 4) * 10) + (v & 0x0F)); }
static uint8_t bin2bcd(uint8_t v) { return (uint8_t)(((v / 10) << 4) | (v % 10)); }

static uint8_t DS3231_IsValid(const DS3231_DateTime_t *t)
{
  if (!t) return 0;
  if (t->year < 2000 || t->year > 2099) return 0;
  if (t->month < 1 || t->month > 12) return 0;
  if (t->day < 1 || t->day > 31) return 0;
  if (t->hour > 23) return 0;
  if (t->min > 59) return 0;
  if (t->sec > 59) return 0;
  return 1;
}
static HAL_StatusTypeDef DS3231_ReadStatus(uint8_t *st)
{
  return HAL_I2C_Mem_Read(&hi2c2, DS3231_ADDR, DS3231_REG_STATUS,
                          I2C_MEMADD_SIZE_8BIT, st, 1, 100);
}
static HAL_StatusTypeDef DS3231_WriteStatus(uint8_t st)
{
  return HAL_I2C_Mem_Write(&hi2c2, DS3231_ADDR, DS3231_REG_STATUS,
                           I2C_MEMADD_SIZE_8BIT, &st, 1, 100);
}
static HAL_StatusTypeDef DS3231_ReadTime(DS3231_DateTime_t *t)
{
  uint8_t buf[7];
  HAL_StatusTypeDef ret = HAL_I2C_Mem_Read(&hi2c2, DS3231_ADDR, DS3231_REG_TIME,
                                          I2C_MEMADD_SIZE_8BIT, buf, 7, 120);
  if (ret != HAL_OK) return ret;

  uint8_t sec = bcd2bin(buf[0] & 0x7F);
  uint8_t min = bcd2bin(buf[1] & 0x7F);

  uint8_t hr_raw = buf[2];
  uint8_t hour;
  if (hr_raw & 0x40) {
    uint8_t h12 = bcd2bin(hr_raw & 0x1F);
    uint8_t pm  = (hr_raw & 0x20) ? 1 : 0;
    hour = (h12 % 12) + (pm ? 12 : 0);
  } else {
    hour = bcd2bin(hr_raw & 0x3F);
  }

  uint8_t day   = bcd2bin(buf[4] & 0x3F);
  uint8_t month = bcd2bin(buf[5] & 0x1F);
  uint16_t year = 2000 + bcd2bin(buf[6]);

  t->sec = sec; t->min = min; t->hour = hour;
  t->day = day; t->month = month; t->year = year;
  return HAL_OK;
}
static HAL_StatusTypeDef DS3231_SetTime(const DS3231_DateTime_t *t)
{
  if (!DS3231_IsValid(t)) return HAL_ERROR;

  uint8_t buf[7];
  buf[0] = bin2bcd(t->sec);
  buf[1] = bin2bcd(t->min);
  buf[2] = bin2bcd(t->hour);
  buf[3] = 0x01;
  buf[4] = bin2bcd(t->day);
  buf[5] = bin2bcd(t->month);
  buf[6] = bin2bcd((uint8_t)(t->year - 2000));

  return HAL_I2C_Mem_Write(&hi2c2, DS3231_ADDR, DS3231_REG_TIME,
                           I2C_MEMADD_SIZE_8BIT, buf, 7, 150);
}
static uint8_t DS3231_FromCompileTime(DS3231_DateTime_t *t)
{
  if (!t) return 0;

  const char *d = __DATE__;
  const char *ti = __TIME__;
  char mon[4] = { d[0], d[1], d[2], 0 };
  uint8_t month = 0;

  if      (!strcmp(mon, "Jan")) month = 1;
  else if (!strcmp(mon, "Feb")) month = 2;
  else if (!strcmp(mon, "Mar")) month = 3;
  else if (!strcmp(mon, "Apr")) month = 4;
  else if (!strcmp(mon, "May")) month = 5;
  else if (!strcmp(mon, "Jun")) month = 6;
  else if (!strcmp(mon, "Jul")) month = 7;
  else if (!strcmp(mon, "Aug")) month = 8;
  else if (!strcmp(mon, "Sep")) month = 9;
  else if (!strcmp(mon, "Oct")) month = 10;
  else if (!strcmp(mon, "Nov")) month = 11;
  else if (!strcmp(mon, "Dec")) month = 12;
  else return 0;

  uint8_t day = (uint8_t)((d[4] == ' ') ? (d[5]-'0') : ((d[4]-'0')*10 + (d[5]-'0')));
  uint16_t year = (uint16_t)((d[7]-'0')*1000 + (d[8]-'0')*100 + (d[9]-'0')*10 + (d[10]-'0'));

  uint8_t hour = (uint8_t)((ti[0]-'0')*10 + (ti[1]-'0'));
  uint8_t min  = (uint8_t)((ti[3]-'0')*10 + (ti[4]-'0'));
  uint8_t sec  = (uint8_t)((ti[6]-'0')*10 + (ti[7]-'0'));

  t->year = year; t->month = month; t->day = day;
  t->hour = hour; t->min = min; t->sec = sec;
  return DS3231_IsValid(t);
}
static uint8_t DS3231_Init_Check(DS3231_DateTime_t *now_out)
{
  uint8_t st = 0;
  DS3231_DateTime_t t;
  memset(&t, 0, sizeof(t));

  if (DS3231_ReadStatus(&st) != HAL_OK) return 0;
  uint8_t osf = (st & 0x80) ? 1 : 0;

  uint8_t need_set = 0;

#if DS3231_FORCE_SET_TIME
  need_set = 1;
#else
  if (DS3231_ReadTime(&t) != HAL_OK) need_set = 1;
  else if (!DS3231_IsValid(&t))      need_set = 1;
  else if (osf)                      need_set = 1;
#endif

  if (need_set) {
    DS3231_DateTime_t set;
    memset(&set, 0, sizeof(set));

#if DS3231_FORCE_SET_TIME
    set.year  = DS3231_DEFAULT_YEAR;
    set.month = DS3231_DEFAULT_MONTH;
    set.day   = DS3231_DEFAULT_DAY;
    set.hour  = DS3231_DEFAULT_HOUR;
    set.min   = DS3231_DEFAULT_MIN;
    set.sec   = DS3231_DEFAULT_SEC;
#else
    if (!DS3231_FromCompileTime(&set)) {
      set.year  = DS3231_DEFAULT_YEAR;
      set.month = DS3231_DEFAULT_MONTH;
      set.day   = DS3231_DEFAULT_DAY;
      set.hour  = DS3231_DEFAULT_HOUR;
      set.min   = DS3231_DEFAULT_MIN;
      set.sec   = DS3231_DEFAULT_SEC;
    }
#endif

    if (DS3231_SetTime(&set) != HAL_OK) return 0;

    st &= (uint8_t)~0x80;
    (void)DS3231_WriteStatus(st);

    t = set;
  } else {
    if (DS3231_ReadTime(&t) != HAL_OK) return 0;
    if (!DS3231_IsValid(&t)) return 0;
  }

  if (now_out) *now_out = t;
  return 1;
}

/* ============================ PZEM-017 (UART1/RS485) ======================= */
typedef struct {
    float voltage;
    float current;
    float power;
    float energy;
    uint16_t alarm_hi;
    uint16_t alarm_lo;
    HAL_StatusTypeDef status;
} PZEM_Meas_t;

#define PZEM_SLAVE_ADDR      0x01

#define RS485_USE_DIR_PIN    0
#if (RS485_USE_DIR_PIN == 1)
#define RS485_DIR_PORT       GPIOA
#define RS485_DIR_PIN        GPIO_PIN_8
#endif

extern UART_HandleTypeDef huart1;

static void RS485_SetTransmit(void)
{
#if (RS485_USE_DIR_PIN == 1)
    HAL_GPIO_WritePin(RS485_DIR_PORT, RS485_DIR_PIN, GPIO_PIN_SET);
#endif
}
static void RS485_SetReceive(void)
{
#if (RS485_USE_DIR_PIN == 1)
    HAL_GPIO_WritePin(RS485_DIR_PORT, RS485_DIR_PIN, GPIO_PIN_RESET);
#endif
}
static uint16_t Modbus_CRC16(uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t pos = 0; pos < len; pos++) {
        crc ^= buf[pos];
        for (uint8_t i = 0; i < 8; i++) {
            if (crc & 0x0001) { crc >>= 1; crc ^= 0xA001; }
            else              { crc >>= 1; }
        }
    }
    return crc;
}
static PZEM_Meas_t PZEM_ReadMeasurements(void)
{
    PZEM_Meas_t result;
    memset(&result, 0, sizeof(result));

    uint8_t tx[8];
    uint8_t rx[21];
    uint16_t crc;

    tx[0] = PZEM_SLAVE_ADDR;
    tx[1] = 0x04;
    tx[2] = 0x00;
    tx[3] = 0x00;
    tx[4] = 0x00;
    tx[5] = 0x08;

    crc = Modbus_CRC16(tx, 6);
    tx[6] = crc & 0xFF;
    tx[7] = (crc >> 8) & 0xFF;

#ifdef __HAL_UART_FLUSH_DRREGISTER
    __HAL_UART_FLUSH_DRREGISTER(&huart1);
#endif
#ifdef UART_FLAG_ORE
    __HAL_UART_CLEAR_OREFLAG(&huart1);
#endif

    RS485_SetTransmit();
    result.status = HAL_UART_Transmit(&huart1, tx, 8, 200);
    if (result.status != HAL_OK) {
        RS485_SetReceive();
        return result;
    }

    uint32_t t0 = HAL_GetTick();
    while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TC) == RESET) {
      if (HAL_GetTick() - t0 > 50) break;
    }
    RS485_SetReceive();

    result.status = HAL_UART_Receive(&huart1, rx, 21, 300);
    if (result.status != HAL_OK) return result;

    if (rx[0] != PZEM_SLAVE_ADDR || rx[1] != 0x04 || rx[2] != 16) {
        result.status = HAL_ERROR;
        return result;
    }

    uint16_t crc_calc = Modbus_CRC16(rx, 19);
    uint16_t crc_recv = (uint16_t)rx[19] | ((uint16_t)rx[20] << 8);
    if (crc_calc != crc_recv) {
        result.status = HAL_ERROR;
        return result;
    }

    uint16_t v_raw   = ((uint16_t)rx[3]  << 8) | rx[4];
    uint16_t i_raw   = ((uint16_t)rx[5]  << 8) | rx[6];
    uint16_t p_low   = ((uint16_t)rx[7]  << 8) | rx[8];
    uint16_t p_high  = ((uint16_t)rx[9]  << 8) | rx[10];
    uint16_t e_low   = ((uint16_t)rx[11] << 8) | rx[12];
    uint16_t e_high  = ((uint16_t)rx[13] << 8) | rx[14];
    uint16_t alarmHi = ((uint16_t)rx[15] << 8) | rx[16];
    uint16_t alarmLo = ((uint16_t)rx[17] << 8) | rx[18];

    uint32_t p_raw = ((uint32_t)p_high << 16) | p_low;
    uint32_t e_raw = ((uint32_t)e_high << 16) | e_low;

    result.voltage  = v_raw * 0.01f;
    result.current  = i_raw * 0.01f;
    result.power    = p_raw * 0.1f;
    result.energy   = (float)e_raw;
    result.alarm_hi = alarmHi;
    result.alarm_lo = alarmLo;
    result.status   = HAL_OK;
    return result;
}

/* ---------------- Global ------------------------------------------ */
LoRa myLoRa;
volatile uint8_t  g_ver    = 0;
volatile uint16_t g_init   = 0;
volatile uint32_t g_tx_cnt = 0;
volatile uint8_t  g_beat   = 0;

volatile uint32_t g_flash_id  = 0;
volatile uint32_t g_log_next  = FLASH_LOG_BASE_ADDR;

PZEM_Meas_t       g_pzem;

static DHT_DataTypedef g_dht;
static volatile uint8_t g_dht_ok = 0;

/* ============================ RELAY OUTPUTS =============================== */
#define RELAY_ACTIVE_LOW     1

#define RELAY_FAN_PORT       GPIOA
#define RELAY_FAN_PIN        GPIO_PIN_0
#define RELAY_HEAT_PORT      GPIOA
#define RELAY_HEAT_PIN       GPIO_PIN_1
#define RELAY_BUZZ_PORT      GPIOA
#define RELAY_BUZZ_PIN       GPIO_PIN_2

static volatile uint8_t g_fan_on  = 0;
static volatile uint8_t g_heat_on = 0;
static volatile uint8_t g_buzz_on = 0;

/* ====== DOWNLINK MODE (AUTO/MANUAL) ====== */
typedef enum { MODE_AUTO = 0, MODE_MANUAL = 1 } ctrl_mode_t;
static volatile ctrl_mode_t g_ctrl_mode = MODE_AUTO;
static inline const char* CtrlMode_ToStr(ctrl_mode_t m)
{
  return (m == MODE_MANUAL) ? "MANUAL" : "AUTO";
}
static volatile uint32_t g_manual_until_ms = 0;
static volatile uint32_t g_last_cmd_seq = 0;

static inline void RelayWrite(GPIO_TypeDef *port, uint16_t pin, uint8_t on)
{
#if RELAY_ACTIVE_LOW
  HAL_GPIO_WritePin(port, pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
#else
  HAL_GPIO_WritePin(port, pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
#endif
}
static inline void Fan_Set(uint8_t on)   { g_fan_on  = on ? 1 : 0; RelayWrite(RELAY_FAN_PORT,  RELAY_FAN_PIN,  g_fan_on); }
static inline void Heat_Set(uint8_t on)  { g_heat_on = on ? 1 : 0; RelayWrite(RELAY_HEAT_PORT, RELAY_HEAT_PIN, g_heat_on); }
static inline void Buzz_Set(uint8_t on)  { g_buzz_on = on ? 1 : 0; RelayWrite(RELAY_BUZZ_PORT, RELAY_BUZZ_PIN, g_buzz_on); }

#define FAN_ON_TEMP_C        26.0f
#define FAN_ON_RH_PCT        85.0f
#define FAN_OFF_TEMP_C       25.0f
#define FAN_OFF_RH_PCT       80.0f
#define FAN_ON_DELAY_MS      3000u

#define HEAT_ON_TEMP_C       15.0f
#define HEAT_OFF_TEMP_C      17.0f

#define BUZZ_ON_VOLT_V       12.5f
#define BUZZ_OFF_VOLT_V      12.0f

/* ====== TFT layout helpers ====== */
static void TFT_ClearRow(uint8_t row) { lcd_print20(row, ""); }
static void TFT_InitLayout(void)
{
  for (uint8_t i = 0; i < LCD_ROWS; i++) TFT_ClearRow(i);
  lcd_print20(TFT_ROW_1_TITLE, "       NODE A       ");
  TFT_ClearRow(TFT_ROW_2_BLANK);
  TFT_ClearRow(TFT_ROW_4_BLANK);
  TFT_ClearRow(TFT_ROW_7_BLANK);
  TFT_ClearRow(TFT_ROW_8_BLANK);
  TFT_ClearRow(TFT_ROW_10_BLANK);
}
static void TFT_Update_RTC_Line(void)
{
  char l[21];
  snprintf(l, sizeof(l), "%02u-%02u-%04u %02u:%02u:%02u",
           (unsigned)g_rtc_now.day, (unsigned)g_rtc_now.month, (unsigned)g_rtc_now.year,
           (unsigned)g_rtc_now.hour, (unsigned)g_rtc_now.min, (unsigned)g_rtc_now.sec);
  lcd_print20(TFT_ROW_3_RTC, l);
}
static void TFT_Update_PZEM_Lines(void)
{
  char l_ui[21];
  char l_p[21];

  if (g_pzem.status == HAL_OK) {
    uint32_t v100 = (uint32_t)(g_pzem.voltage*100.0f + 0.5f);
    uint32_t i100 = (uint32_t)(g_pzem.current*100.0f + 0.5f);
    uint32_t p10  = (uint32_t)(g_pzem.power*10.0f   + 0.5f);

    snprintf(l_ui, sizeof(l_ui), "U=%lu.%02luV   I=%lu.%02luA",
             v100/100, v100%100, i100/100, i100%100);

    snprintf(l_p, sizeof(l_p), "P=%lu.%01luW     PZ=OK",
             p10/10, p10%10);
  } else {
    snprintf(l_ui, sizeof(l_ui), "PZEM: READ FAIL");
    snprintf(l_p,  sizeof(l_p),  "PZ=FAIL st=%d", (int)g_pzem.status);
  }

  lcd_print20(TFT_ROW_5_PZEM_UI, l_ui);
  lcd_print20(TFT_ROW_6_PZEM_P,  l_p);
}
static void Status_UpdateLine11(void)
{
  char s[21];
  snprintf(s, sizeof(s), "%c F:%s H:%s AL:%s",
           (g_ctrl_mode==MODE_MANUAL) ? 'M' : 'A',
           g_fan_on ? "ON " : "OFF",
           g_heat_on? "ON " : "OFF",
           g_buzz_on? "ON " : "OFF");
  lcd_print20(TFT_ROW_11_STATUS, s);
}
static void DHT_Task_UpdateLine9(void)
{
  static int prev_t = 0x7FFFFFFF;
  static int prev_h = 0x7FFFFFFF;

  DHT_GetData(&g_dht);

  if (g_dht.Temperature == 0 && g_dht.Humidity == 0) {
    g_dht_ok = 0;
    lcd_print20(TFT_ROW_9_DHT, "DHT: ERR (0/0)     ");
    return;
  }

  g_dht_ok = 1;

  int t100 = (int)(g_dht.Temperature * 100.0f + (g_dht.Temperature >= 0 ? 0.5f : -0.5f));
  int h100 = (int)(g_dht.Humidity    * 100.0f + 0.5f);
  if (t100 == prev_t && h100 == prev_h) return;
  prev_t = t100; prev_h = h100;

  char l[21];
  snprintf(l, sizeof(l), "T=%d.%02dC   H=%d.%02d%%",
           t100/100, abs(t100%100), h100/100, h100%100);
  lcd_print20(TFT_ROW_9_DHT, l);
}
static void Control_Outputs(void)
{
  if (g_ctrl_mode == MODE_MANUAL) {
    if (g_manual_until_ms != 0 && (int32_t)(HAL_GetTick() - g_manual_until_ms) >= 0) {
      g_ctrl_mode = MODE_AUTO;
      g_manual_until_ms = 0;
      cdc_print("[MODE] AUTO (manual timeout)\r\n");
    } else {
      Status_UpdateLine11();
      return;
    }
  }

  if (!g_dht_ok) {
    Fan_Set(0);
    Heat_Set(0);
  } else {
    float T  = g_dht.Temperature;
    float RH = g_dht.Humidity;

    if (!g_heat_on) { if (T <= HEAT_ON_TEMP_C) Heat_Set(1); }
    else            { if (T >= HEAT_OFF_TEMP_C) Heat_Set(0); }

    static uint32_t fan_on_start = 0;
    uint8_t cond_on  = (T >= FAN_ON_TEMP_C) || (RH >= FAN_ON_RH_PCT);
    uint8_t cond_off = (T <= FAN_OFF_TEMP_C) && (RH <= FAN_OFF_RH_PCT);

    if (!g_fan_on) {
      if (cond_on) {
        if (fan_on_start == 0) fan_on_start = HAL_GetTick();
        if ((HAL_GetTick() - fan_on_start) >= FAN_ON_DELAY_MS) {
          Fan_Set(1);
          fan_on_start = 0;
        }
      } else fan_on_start = 0;
    } else {
      if (cond_off) {
        Fan_Set(0);
        fan_on_start = 0;
      }
    }
  }

  if (g_pzem.status != HAL_OK) {
    Buzz_Set(0);
  } else {
    float V = g_pzem.voltage;
    if (!g_buzz_on) { if (V > BUZZ_ON_VOLT_V) Buzz_Set(1); }
    else            { if (V < BUZZ_OFF_VOLT_V) Buzz_Set(0); }
  }

  Status_UpdateLine11();
}

/* ============================ TFT text helpers ---------------------------- */
static void lcd_print20(uint8_t row, const char *s)
{
  if (row >= LCD_ROWS) return;

  char buf[LCD_COLS + 1];
  size_t L = strlen(s);
  if (L > LCD_COLS) L = LCD_COLS;
  memcpy(buf, s, L);
  while (L < LCD_COLS) buf[L++] = ' ';
  buf[LCD_COLS] = '\0';

  uint16_t y = row * LCD_CHAR_H;
  ST7789_DrawString(0, y, buf, COLOR_GREEN, COLOR_BLACK, LCD_FONT_SCALE);
}

/* ============================ JSON + CRC16 + ACK + Replay ================= */
#define JSON_VER             1
#define NODE_ID              "A"
#define JSON_NOCRC_MAX       280
#define JSON_FINAL_MAX       320

#define ACK_TIMEOUT_MS       1500u
#define MAX_RETRY            3u
#define REPLAY_MAX_PER_REQ   20u

static uint32_t g_seq = 0;

/* CRC16-CCITT-FALSE: poly 0x1021 init 0xFFFF */
static uint16_t CRC16_CCITT_FALSE(const uint8_t *data, uint16_t len)
{
  uint16_t crc = 0xFFFF;
  for (uint16_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x8000) crc = (uint16_t)((crc << 1) ^ 0x1021);
      else             crc = (uint16_t)(crc << 1);
    }
  }
  return crc;
}
static void RTC_ToNodeBTime(char *out, size_t n, const DS3231_DateTime_t *t)
{
  if (!out || n < 20 || !t || !DS3231_IsValid(t)) { if (out && n) out[0] = 0; return; }
  snprintf(out, n, "%04u-%02u-%02u %02u:%02u:%02u",
           (unsigned)t->year, (unsigned)t->month, (unsigned)t->day,
           (unsigned)t->hour, (unsigned)t->min, (unsigned)t->sec);
}
static void json_sanitize(char *dst, size_t n, const char *src)
{
  if (!dst || n == 0) return;
  size_t p = 0;
  if (!src) src = "";
  while (*src && p + 1 < n) {
    char c = *src++;
    if (c == '"' || c == '\\') c = '_';
    if ((unsigned char)c < 0x20) c = ' ';
    dst[p++] = c;
  }
  dst[p] = 0;
}
static int Build_JSON_NoCRC_DATA(char *out, size_t n, uint32_t seq, const DS3231_DateTime_t *ts)
{
  if (!out || n < 150) return -1;

  char time_s[24];
  RTC_ToNodeBTime(time_s, sizeof(time_s), ts);

  const char *mode_s = CtrlMode_ToStr((ctrl_mode_t)g_ctrl_mode);

  uint16_t v100=0, i100=0; uint32_t p10=0, e_wh=0;
  if (g_pzem.status == HAL_OK) {
    v100 = (uint16_t)(g_pzem.voltage * 100.0f + 0.5f);
    i100 = (uint16_t)(g_pzem.current * 100.0f + 0.5f);
    p10  = (uint32_t)(g_pzem.power   * 10.0f  + 0.5f);
    e_wh = (uint32_t)(g_pzem.energy  + 0.5f);
  }

  int16_t t100 = 0; uint16_t rh100 = 0;
  if (g_dht_ok) {
    t100  = (int16_t)(g_dht.Temperature * 100.0f + (g_dht.Temperature >= 0 ? 0.5f : -0.5f));
    rh100 = (uint16_t)(g_dht.Humidity    * 100.0f + 0.5f);
  }

  int w = snprintf(out, n,
    "{\"ver\":%d,\"node\":\"%s\",\"type\":\"DATA\",\"seq\":%lu,\"time\":\"%s\",\"mode\":\"%s\","
    "\"dht\":{\"ok\":%u,\"t100\":%d,\"rh100\":%u},"
    "\"pzem\":{\"ok\":%u,\"v100\":%u,\"i100\":%u,\"p10\":%lu,\"e_wh\":%lu},"
    "\"io\":{\"fan\":%u,\"heat\":%u,\"buzz\":%u}}",
    JSON_VER, NODE_ID, (unsigned long)seq, time_s, mode_s,
    (unsigned)g_dht_ok, (int)t100, (unsigned)rh100,
    (unsigned)(g_pzem.status==HAL_OK), (unsigned)v100, (unsigned)i100,
    (unsigned long)p10, (unsigned long)e_wh,
    (unsigned)g_fan_on, (unsigned)g_heat_on, (unsigned)g_buzz_on
  );

  if (w <= 0 || (size_t)w >= n) return -1;
  return w;
}
static int Build_JSON_NoCRC_LOG(char *out, size_t n, uint32_t seq,
                                const DS3231_DateTime_t *ts,
                                const char *event, int code, const char *msg)
{
  if (!out || n < 110) return -1;

  char time_s[24];
  RTC_ToNodeBTime(time_s, sizeof(time_s), ts);

  const char *mode_s = CtrlMode_ToStr((ctrl_mode_t)g_ctrl_mode);

  char ev[40], m[80];
  json_sanitize(ev, sizeof(ev), event ? event : "EVENT");
  json_sanitize(m,  sizeof(m),  msg   ? msg   : "");

  int w = snprintf(out, n,
    "{\"ver\":%d,\"node\":\"%s\",\"type\":\"LOG\",\"seq\":%lu,\"time\":\"%s\",\"mode\":\"%s\","
    "\"event\":\"%s\",\"code\":%d,\"msg\":\"%s\"}",
    JSON_VER, NODE_ID, (unsigned long)seq, time_s, mode_s, ev, code, m
  );

  if (w <= 0 || (size_t)w >= n) return -1;
  return w;
}
static int JSON_AddCRC(char *out_final, size_t n_final,
                       const char *json_no_crc, uint16_t crc)
{
  if (!out_final || !json_no_crc) return -1;
  size_t L = strlen(json_no_crc);
  if (L < 2 || json_no_crc[L - 1] != '}') return -1;

  if (L + 18 >= n_final) return -1;
  memcpy(out_final, json_no_crc, L - 1);

  int w = snprintf(out_final + (L - 1), n_final - (L - 1),
                   ",\"crc\":\"%04X\"}", (unsigned)crc);
  if (w <= 0) return -1;

  return (int)((L - 1) + (size_t)w);
}

/* ============================ Flash log record ============================ */
static void FlashLog_WriteRecord(uint32_t seq, const DS3231_DateTime_t *ts, uint8_t rtc_ok,
                                 const uint8_t *payload, uint8_t len)
{
  (void)rtc_ok;
  if (!payload || len == 0) return;
  if (!ts || !DS3231_IsValid(ts)) return;

  uint8_t rec[320];
  uint16_t p = 0;

  if ((uint32_t)(17 + len + 2) > sizeof(rec)) return;

  rec[p++] = 'L'; rec[p++] = 'O'; rec[p++] = 'G'; rec[p++] = '1';

  rec[p++] = (uint8_t)(seq & 0xFF);
  rec[p++] = (uint8_t)((seq >> 8) & 0xFF);
  rec[p++] = (uint8_t)((seq >> 16) & 0xFF);
  rec[p++] = (uint8_t)((seq >> 24) & 0xFF);

  uint16_t year = ts->year;
  rec[p++] = (uint8_t)(year & 0xFF);
  rec[p++] = (uint8_t)((year >> 8) & 0xFF);

  rec[p++] = ts->month;
  rec[p++] = ts->day;
  rec[p++] = ts->hour;
  rec[p++] = ts->min;
  rec[p++] = ts->sec;

  rec[p++] = 1;
  rec[p++] = len;

  memcpy(&rec[p], payload, len);
  p += len;

  uint16_t crc2 = Modbus_CRC16(rec, p);
  rec[p++] = (uint8_t)(crc2 & 0xFF);
  rec[p++] = (uint8_t)((crc2 >> 8) & 0xFF);

  if (g_log_next + p <= FLASH_LOG_MAX_ADDR) {
    W25Q_Write(g_log_next, rec, p);
    g_log_next += p;
  }
}
static uint8_t FlashLog_FindPayloadBySeq(uint32_t seq_want, uint8_t *out, uint8_t out_max, uint8_t *out_len)
{
  uint32_t addr = FLASH_LOG_BASE_ADDR;

  while (addr + 17 + 2 <= g_log_next) {
    uint8_t hdr[17];
    W25Q_Read(addr, hdr, 17);

    if (hdr[0] != 'L' || hdr[1] != 'O' || hdr[2] != 'G' || hdr[3] != '1') {
      return 0;
    }

    uint32_t seq =  (uint32_t)hdr[4]
                  | ((uint32_t)hdr[5] << 8)
                  | ((uint32_t)hdr[6] << 16)
                  | ((uint32_t)hdr[7] << 24);

    uint8_t len = hdr[16];
    uint32_t rec_len = (uint32_t)(17 + len + 2);

    if (addr + rec_len > g_log_next) return 0;

    if (seq == seq_want) {
      if (len > out_max) len = out_max;
      W25Q_Read(addr + 17, out, len);
      if (out_len) *out_len = len;
      return 1;
    }

    addr += rec_len;
  }
  return 0;
}

/* ============================ LoRa RF/PHY config ========================== */
static void LoRa_Config_Profile_JSON(LoRa *l)
{
  l->frequency             = 433;
  l->spredingFactor        = SF_9;
  l->bandWidth             = BW_125KHz;
  l->crcRate               = CR_4_5;
  l->power                 = POWER_17db;
  l->overCurrentProtection = 100;
  l->preamble              = 14;
}
static void LoRa_SetRxSymbTimeout(LoRa *l, uint16_t symb)
{
  if (!l) return;
  if (symb > 0x3FF) symb = 0x3FF;

  uint8_t mc2 = LoRa_read(l, RegModemConfig2);
  mc2 = (uint8_t)((mc2 & 0xFC) | ((symb >> 8) & 0x03));
  LoRa_write(l, RegModemConfig2, mc2);
  LoRa_write(l, RegSymbTimeoutLsb, (uint8_t)(symb & 0xFF));
}

/* ============================ ACK/REQ + DOWNLINK CMD ====================== */
static uint8_t Parse_ACK_NodeBStyle(const char *s, uint32_t *ack_val)
{
  if (!s || !ack_val) return 0;
  const char *p = strstr(s, "\"ack\":");
  if (!p) return 0;
  *ack_val = (uint32_t)strtoul(p + 6, NULL, 10);
  return 1;
}
static uint8_t Parse_REQ(const char *s, uint32_t *from_seq, uint32_t *to_seq)
{
  if (!s) return 0;
  if (!strstr(s, "\"type\":\"REQ\"")) return 0;

  const char *p = strstr(s, "\"from\":");
  if (!p) return 0;
  *from_seq = (uint32_t)strtoul(p + 7, NULL, 10);

  p = strstr(s, "\"to\":");
  if (!p) return 0;
  *to_seq = (uint32_t)strtoul(p + 5, NULL, 10);

  return 1;
}
static const char* find_cmd_obj(const char *s)
{
  if (!s) return NULL;
  const char *p = strstr(s, "\"cmd\"");
  if (!p) return NULL;
  p = strchr(p, '{');
  return p;
}
static int json_get_int_simple(const char *s, const char *key, int *out)
{
  if (!s || !key || !out) return 0;
  const char *p = strstr(s, key);
  if (!p) return 0;
  p = strchr(p, ':');
  if (!p) return 0;
  p++;
  while (*p == ' ' || *p == '\t') p++;
  *out = (int)strtol(p, NULL, 10);
  return 1;
}
static int json_get_str_simple(const char *s, const char *key, char *out, int out_sz)
{
  if (!s || !key || !out || out_sz < 2) return 0;
  const char *p = strstr(s, key);
  if (!p) return 0;
  p = strchr(p, ':');
  if (!p) return 0;
  p++;
  while (*p == ' ' || *p == '\t') p++;
  if (*p != '"') return 0;
  p++;
  int i = 0;
  while (*p && *p != '"' && i < out_sz - 1) out[i++] = *p++;
  out[i] = 0;
  return (i > 0);
}
static void Apply_Downlink_Cmd_FromAck(const char *ack_json, uint32_t cur_seq)
{
  const char *c = find_cmd_obj(ack_json);
  if (!c) return;

  if (g_last_cmd_seq == cur_seq) return;
  g_last_cmd_seq = cur_seq;

  char mode[12] = {0};
  int fan = -1, heat = -1, buzz = -1;
  int hold = -1;

  if (json_get_str_simple(c, "\"mode\"", mode, (int)sizeof(mode))) {
    if (strcmp(mode, "AUTO") == 0) {
      g_ctrl_mode = MODE_AUTO;
      g_manual_until_ms = 0;
      cdc_print("[MODE] AUTO\r\n");
    } else if (strcmp(mode, "MANUAL") == 0) {
      g_ctrl_mode = MODE_MANUAL;
      cdc_print("[MODE] MANUAL\r\n");
    }
  }

  if (json_get_int_simple(c, "\"hold\"", &hold)) {
    if (hold > 0) g_manual_until_ms = HAL_GetTick() + (uint32_t)hold * 1000u;
    else          g_manual_until_ms = 0;
  }

  if (g_ctrl_mode == MODE_MANUAL) {
    if (json_get_int_simple(c, "\"fan\"",  &fan))  Fan_Set((uint8_t)(fan ? 1 : 0));
    if (json_get_int_simple(c, "\"heat\"", &heat)) Heat_Set((uint8_t)(heat ? 1 : 0));
    if (json_get_int_simple(c, "\"buzz\"", &buzz)) Buzz_Set((uint8_t)(buzz ? 1 : 0));
    Status_UpdateLine11();
    cdc_printf("[CMD] fan=%d heat=%d buzz=%d hold=%d\r\n", fan, heat, buzz, hold);
  }
}

/* ============================ LoRa TX STATE MACHINE ======================= */
#define LORA_TXDONE_TIMEOUT_MS   3500u

typedef enum {
  LTX_IDLE = 0,
  LTX_SENDING,
  LTX_WAIT_ACK,
  LTX_BACKOFF
} ltx_state_t;

typedef struct {
  ltx_state_t state;

  uint8_t  buf[JSON_FINAL_MAX];
  uint8_t  len;
  uint32_t seq;
  uint8_t  need_ack;

  uint8_t  retry;
  uint32_t t_start;
  uint32_t deadline;
  uint32_t backoff_until;

  uint8_t  rx_active;
  uint8_t  printed_once;
} lora_txsm_t;

static lora_txsm_t g_ltx;

/* 1-slot queue */
static uint8_t  g_next_pending = 0;
static uint8_t  g_next_buf[JSON_FINAL_MAX];
static uint8_t  g_next_len = 0;
static uint32_t g_next_seq = 0;

/* Replay plan */
static uint8_t  g_replay_active = 0;
static uint32_t g_replay_from = 0, g_replay_to = 0, g_replay_cur = 0;
static uint32_t g_replay_sent = 0;

/* ===== PRNG for jitter/backoff ===== */
static uint32_t prng32 = 0xA5A5C3C3u;
static uint32_t fast_rand32(void)
{
  prng32 = prng32 * 1664525u + 1013904223u + HAL_GetTick();
  return prng32;
}
/* STM32F103 unique ID to seed (safe even if not used) */
#define UID_BASE_F103   (0x1FFFF7E8u)
static void prng_seed_hw(void)
{
  uint32_t u0 = *(uint32_t*)(UID_BASE_F103 + 0);
  uint32_t u1 = *(uint32_t*)(UID_BASE_F103 + 4);
  uint32_t u2 = *(uint32_t*)(UID_BASE_F103 + 8);
  prng32 ^= (u0 ^ (u1<<1) ^ (u2<<2) ^ g_flash_id ^ HAL_GetTick());
  (void)fast_rand32(); (void)fast_rand32();
}

#define RETRY_BACKOFF_BASE_MS   200u
#define RETRY_BACKOFF_RAND_MS   400u

static inline uint8_t LoRa_IsBusyCritical(void)
{
  return (g_ltx.state == LTX_SENDING || g_ltx.state == LTX_WAIT_ACK);
}
static uint32_t LTX_CalcBackoffMs(uint8_t retry)
{
  uint32_t base = RETRY_BACKOFF_BASE_MS * (uint32_t)(retry + 1u);
  if (base > 800u) base = 800u;
  return base + (fast_rand32() % (RETRY_BACKOFF_RAND_MS + 1u));
}

/* ---------- Non-blocking TX start / poll done ---------- */
static void LoRa_TxStart_Raw(LoRa *l, const uint8_t *data, uint8_t len)
{
  const uint8_t FIFO_TX_BASE = 0x80;

  uint8_t op = LoRa_read(l, RegOpMode);
  if ((op & 0x80) == 0) {
    op = (op & 0x07) | 0x80;
    LoRa_write(l, RegOpMode, op);
    HAL_Delay(1);
  }

  op = LoRa_read(l, RegOpMode);
  op = (op & 0xF8) | LORA_MODE_STDBY;
  LoRa_write(l, RegOpMode, op);

  LoRa_write(l, RegIrqFlags, 0xFF);
  LoRa_write(l, RegIrqFlagsMask, 0x00);

  LoRa_write(l, RegFifoTxBaseAddr, FIFO_TX_BASE);
  LoRa_write(l, RegFifoAddrPtr,    FIFO_TX_BASE);
  for (uint8_t i = 0; i < len; i++) LoRa_write(l, RegFifo, data[i]);
  LoRa_write(l, RegPayloadLength, len);

  uint8_t map1 = LoRa_read(l, RegDioMapping1);
  map1 = (map1 & 0x3F) | 0x40;
  LoRa_write(l, RegDioMapping1, map1);

  op = LoRa_read(l, RegOpMode);
  op = (op & 0xF8) | LORA_MODE_TX;
  LoRa_write(l, RegOpMode, op);
}
static uint8_t LoRa_TxPoll_Done(LoRa *l)
{
  uint8_t irq = LoRa_read(l, RegIrqFlags);
  if (irq & LORA_IRQ_TXDONE) {
    LoRa_write(l, RegIrqFlags, 0xFF);
    uint8_t op = LoRa_read(l, RegOpMode);
    op = (op & 0xF8) | LORA_MODE_STDBY;
    LoRa_write(l, RegOpMode, op);
    return 1;
  }
  return 0;
}

/* ---------- Non-blocking RX single start / poll ---------- */
static void LoRa_RxSingle_Start(LoRa *l)
{
  uint8_t op = LoRa_read(l, RegOpMode);
  if ((op & 0x80) == 0) {
    op = (op & 0x07) | 0x80;
    LoRa_write(l, RegOpMode, op);
    HAL_Delay(1);
  }

  op = LoRa_read(l, RegOpMode);
  op = (op & 0xF8) | LORA_MODE_STDBY;
  LoRa_write(l, RegOpMode, op);

  LoRa_SetRxSymbTimeout(l, 0x3FF);

  LoRa_write(l, RegIrqFlags, 0xFF);
  LoRa_write(l, RegFifoRxBaseAddr, 0x00);
  LoRa_write(l, RegFifoAddrPtr,    0x00);

  uint8_t map1 = LoRa_read(l, RegDioMapping1);
  map1 = (map1 & 0x3F) | 0x00;
  LoRa_write(l, RegDioMapping1, map1);

  op = LoRa_read(l, RegOpMode);
  op = (op & 0xF8) | LORA_MODE_RXSINGLE;
  LoRa_write(l, RegOpMode, op);
}
static int LoRa_RxSingle_Poll(LoRa *l, uint8_t *out, uint8_t out_max)
{
  uint8_t irq = LoRa_read(l, RegIrqFlags);

  if (irq & LORA_IRQ_RXDONE) {

    if (irq & LORA_IRQ_PAYLOADCRCERR) {
      LoRa_write(l, RegIrqFlags, 0xFF);
      LoRa_RxSingle_Start(l);
      return -1;
    }

    uint8_t nbytes  = LoRa_read(l, RegRxNbBytes);
    uint8_t curAddr = LoRa_read(l, RegFifoRxCurrentAddr);
    LoRa_write(l, RegFifoAddrPtr, curAddr);

    if (nbytes > out_max) nbytes = out_max;
    for (uint8_t i = 0; i < nbytes; i++) out[i] = LoRa_read(l, RegFifo);

    LoRa_write(l, RegIrqFlags, 0xFF);
    return (int)nbytes;
  }

  if (irq & LORA_IRQ_RXTIMEOUT) {
    LoRa_write(l, RegIrqFlags, 0xFF);
    LoRa_RxSingle_Start(l);
  }

  return 0;
}

/* ---------- TXSM helpers ---------- */
static void LTX_ResetToIdle(void)
{
  memset(&g_ltx, 0, sizeof(g_ltx));
  g_ltx.state = LTX_IDLE;
  g_ltx.rx_active = 0;
  g_ltx.printed_once = 0;
}
static void LTX_StartCurrentJob(void)
{
  if (g_ltx.len == 0) { LTX_ResetToIdle(); return; }

  if (!g_ltx.printed_once) {
    if (g_ltx.need_ack) cdc_printf("%s\r\n", (char*)g_ltx.buf);
    else cdc_printf("[REPLAY-TX] seq=%lu len=%u\r\n%s\r\n",
                    (unsigned long)g_ltx.seq, (unsigned)g_ltx.len, (char*)g_ltx.buf);
    g_ltx.printed_once = 1;
  }

  LoRa_TxStart_Raw(&myLoRa, g_ltx.buf, g_ltx.len);
  g_ltx.state   = LTX_SENDING;
  g_ltx.t_start = HAL_GetTick();
  g_ltx.deadline = g_ltx.t_start + LORA_TXDONE_TIMEOUT_MS;
  g_ltx.rx_active = 0;
}
static uint8_t LTX_EnqueueAckPacket(const uint8_t *data, uint8_t len, uint32_t seq)
{
  if (!data || len == 0 || len >= JSON_FINAL_MAX) return 0;

  if (g_ltx.state == LTX_IDLE && g_ltx.len == 0) {
    memcpy(g_ltx.buf, data, len);
    g_ltx.len = len;
    g_ltx.seq = seq;
    g_ltx.need_ack = 1;
    g_ltx.retry = 0;
    g_ltx.printed_once = 0;
    LTX_StartCurrentJob();
    return 1;
  }

  memcpy(g_next_buf, data, len);
  g_next_len = len;
  g_next_seq = seq;
  g_next_pending = 1;
  return 1;
}
static void Replay_Schedule(uint32_t from_seq, uint32_t to_seq)
{
  if (to_seq < from_seq) return;
  g_replay_active = 1;
  g_replay_from = from_seq;
  g_replay_to   = to_seq;
  g_replay_cur  = from_seq;
  g_replay_sent = 0;
}
static void LoRa_Task(void)
{
  uint32_t now = HAL_GetTick();

  if (g_ltx.state == LTX_WAIT_ACK) {
    if (!g_ltx.rx_active) {
      LoRa_RxSingle_Start(&myLoRa);
      g_ltx.rx_active = 1;
    }

    uint8_t rxbuf[JSON_FINAL_MAX];
    int n = LoRa_RxSingle_Poll(&myLoRa, rxbuf, (uint8_t)sizeof(rxbuf) - 1);
    if (n > 0) {
      rxbuf[n] = 0;
      cdc_printf("[ACK RX] len=%d payload=\"%s\"\r\n", n, (char*)rxbuf);

      uint32_t ackv = 0;
      if (Parse_ACK_NodeBStyle((char*)rxbuf, &ackv)) {
        if (ackv == (g_ltx.seq + 1u) || ackv == g_ltx.seq) {
          Apply_Downlink_Cmd_FromAck((char*)rxbuf, g_ltx.seq);
          cdc_print("[ACK] received\r\n");
          LTX_ResetToIdle();
        }
      }
    }

    if ((int32_t)(now - g_ltx.deadline) >= 0) {
      if (g_ltx.retry + 1u < MAX_RETRY) {
        g_ltx.retry++;
        uint32_t backoff = LTX_CalcBackoffMs(g_ltx.retry);
        g_ltx.backoff_until = now + backoff;
        g_ltx.state = LTX_BACKOFF;
        g_ltx.rx_active = 0;
      } else {
        cdc_print("[ACK] timeout\r\n");
        LTX_ResetToIdle();
      }
    }
    return;
  }

  if (g_ltx.state == LTX_SENDING) {
    if (LoRa_TxPoll_Done(&myLoRa)) {
      if (g_ltx.need_ack) {
        g_ltx.state = LTX_WAIT_ACK;
        g_ltx.deadline = now + ACK_TIMEOUT_MS;
        LoRa_RxSingle_Start(&myLoRa);
        g_ltx.rx_active = 1;
      } else {
        LTX_ResetToIdle();
      }
      return;
    }

    if ((int32_t)(now - g_ltx.deadline) >= 0) {
      if (g_ltx.retry + 1u < MAX_RETRY) {
        g_ltx.retry++;
        uint32_t backoff = LTX_CalcBackoffMs(g_ltx.retry);
        g_ltx.backoff_until = now + backoff;
        g_ltx.state = LTX_BACKOFF;
      } else {
        cdc_print("[TX] timeout\r\n");
        LTX_ResetToIdle();
      }
      return;
    }
    return;
  }

  if (g_ltx.state == LTX_BACKOFF) {
    if ((int32_t)(now - g_ltx.backoff_until) >= 0) {
      g_ltx.printed_once = 0;
      LTX_StartCurrentJob();
    }
    return;
  }

  if (g_ltx.state == LTX_IDLE) {

    if (g_ltx.len == 0 && g_next_pending) {
      memcpy(g_ltx.buf, g_next_buf, g_next_len);
      g_ltx.len = g_next_len;
      g_ltx.seq = g_next_seq;
      g_ltx.need_ack = 1;
      g_ltx.retry = 0;
      g_ltx.printed_once = 0;
      g_next_pending = 0;
      LTX_StartCurrentJob();
      return;
    }

    if (g_ltx.len == 0 && g_replay_active) {
      if (g_replay_sent >= REPLAY_MAX_PER_REQ || g_replay_cur > g_replay_to) {
        g_replay_active = 0;
      } else {
        uint8_t payload[JSON_FINAL_MAX];
        uint8_t len = 0;
        if (FlashLog_FindPayloadBySeq(g_replay_cur, payload, (uint8_t)sizeof(payload)-1, &len) && len > 0) {
          payload[len] = 0;
          memcpy(g_ltx.buf, payload, len);
          g_ltx.len = len;
          g_ltx.seq = g_replay_cur;
          g_ltx.need_ack = 0;
          g_ltx.retry = 0;
          g_ltx.printed_once = 0;

          g_replay_cur++;
          g_replay_sent++;

          LTX_StartCurrentJob();
          return;
        } else {
          g_replay_cur++;
          g_replay_sent++;
        }
      }
    }

    static uint8_t idle_rx_started = 0;
    static uint8_t rxbuf[JSON_FINAL_MAX];

    if (!idle_rx_started) {
      LoRa_RxSingle_Start(&myLoRa);
      idle_rx_started = 1;
    }

    int n = LoRa_RxSingle_Poll(&myLoRa, rxbuf, (uint8_t)sizeof(rxbuf)-1);
    if (n > 0) {
      rxbuf[n] = 0;
      cdc_printf("[RX-CMD] %s\r\n", (char*)rxbuf);

      uint32_t fromS=0, toS=0;
      if (Parse_REQ((char*)rxbuf, &fromS, &toS)) {
        cdc_printf("[REQ] from=%lu to=%lu\r\n", (unsigned long)fromS, (unsigned long)toS);
        Replay_Schedule(fromS, toS);
      }
    }
  }
}

/* ============================ send_meas / send_event (enqueue) ============ */
static uint8_t send_meas_enqueue(void)
{
  char json_no_crc[JSON_NOCRC_MAX];
  char json_final[JSON_FINAL_MAX];

  uint32_t seq = ++g_seq;

  int n0 = Build_JSON_NoCRC_DATA(json_no_crc, sizeof(json_no_crc), seq, &g_rtc_now);
  if (n0 < 0) return 0;

  uint16_t crc = CRC16_CCITT_FALSE((uint8_t*)json_no_crc, (uint16_t)strlen(json_no_crc));
  int nf = JSON_AddCRC(json_final, sizeof(json_final), json_no_crc, crc);
  if (nf < 0 || nf > 255) return 0;

  FlashLog_WriteRecord(seq, &g_rtc_now, g_rtc_ok, (uint8_t*)json_final, (uint8_t)nf);

  return LTX_EnqueueAckPacket((uint8_t*)json_final, (uint8_t)nf, seq);
}
static uint8_t send_event_enqueue(const char *event, int code, const char *msg)
{
  char json_no_crc[JSON_NOCRC_MAX];
  char json_final[JSON_FINAL_MAX];

  uint32_t seq = ++g_seq;

  int n0 = Build_JSON_NoCRC_LOG(json_no_crc, sizeof(json_no_crc), seq, &g_rtc_now, event, code, msg);
  if (n0 < 0) return 0;

  uint16_t crc = CRC16_CCITT_FALSE((uint8_t*)json_no_crc, (uint16_t)strlen(json_no_crc));
  int nf = JSON_AddCRC(json_final, sizeof(json_final), json_no_crc, crc);
  if (nf < 0 || nf > 255) return 0;

  FlashLog_WriteRecord(seq, &g_rtc_now, g_rtc_ok, (uint8_t*)json_final, (uint8_t)nf);

  return LTX_EnqueueAckPacket((uint8_t*)json_final, (uint8_t)nf, seq);
}

/* ============================ PERIOD CONFIG (LECH PHA + JITTER) ============ */
#define LOOP_1S_MS              1000u
#define TX_PERIOD_MS            4000u

#define USE_RTC_SLOT_SYNC       1
#define TX_SLOT_PERIOD_SEC      4u
#define TX_SLOT_SEC             0u       // Node A = 0 (Node B nen la 2)
#define TX_JITTER_MS            200u     // 0..200ms

// Neu goi bi tre (LoRa busy), tranh gui 2 lan sat nhau:
#define TX_MIN_GAP_MS           3500u    // >= ~3.5s la OK (giu ~4s/lan)

/* Tx scheduler state */
typedef struct {
  uint8_t  pending;
  uint32_t due_ms;
  uint32_t last_tx_ms;
  int32_t  last_slot_id;
  uint32_t last_fallback_anchor_ms;
} txsched_t;

static txsched_t g_txsch;

static void TxSched_Init(void)
{
  memset(&g_txsch, 0, sizeof(g_txsch));
  g_txsch.pending = 0;
  g_txsch.due_ms  = 0;
  g_txsch.last_tx_ms = 0;
  g_txsch.last_slot_id = -1;
  g_txsch.last_fallback_anchor_ms = HAL_GetTick();
}

static inline uint8_t rtc_ok_now(void)
{
  return (g_rtc_ok && DS3231_IsValid(&g_rtc_now));
}

static void TxSched_Tick(uint32_t now)
{
  // 1) neu dang pending va den han + LoRa ranh -> gui
  if (g_txsch.pending) {
    if (!LoRa_IsBusyCritical() && (int32_t)(now - g_txsch.due_ms) >= 0) {
      (void)DS3231_ReadTime(&g_rtc_now);
      (void)send_meas_enqueue();
      g_txsch.pending = 0;
      g_txsch.last_tx_ms = now;
      return;
    }
  }

  // 2) neu chua co pending -> tinh slot / fallback
  if (!g_txsch.pending) {

#if USE_RTC_SLOT_SYNC
    if (rtc_ok_now()) {
      // cap nhat gio RTC nhanh (de slot bat dung giay)
      (void)DS3231_ReadTime(&g_rtc_now);

      uint32_t sec_of_day = (uint32_t)g_rtc_now.hour * 3600u
                          + (uint32_t)g_rtc_now.min  * 60u
                          + (uint32_t)g_rtc_now.sec;

      // slot 4 giay: lech pha bang TX_SLOT_SEC
      if ((sec_of_day % TX_SLOT_PERIOD_SEC) == TX_SLOT_SEC) {

        int32_t sid = (int32_t)(sec_of_day / TX_SLOT_PERIOD_SEC);

        // chi trigger 1 lan moi slot
        if (sid != g_txsch.last_slot_id) {
          g_txsch.last_slot_id = sid;

          // bao dam khoang cach toi thieu (neu goi bi tre se skip slot tiep theo)
          if (g_txsch.last_tx_ms == 0 || (uint32_t)(now - g_txsch.last_tx_ms) >= TX_MIN_GAP_MS) {
            g_txsch.due_ms = now + (fast_rand32() % (TX_JITTER_MS + 1u));
            g_txsch.pending = 1;
          }
        }
      }

      return; // RTC ok -> khong dung fallback
    }
#endif

    // fallback theo tick neu RTC loi
    if (g_txsch.last_tx_ms == 0) {
      g_txsch.last_tx_ms = now;
      g_txsch.last_fallback_anchor_ms = now;
      return;
    }

    if ((uint32_t)(now - g_txsch.last_fallback_anchor_ms) >= TX_PERIOD_MS) {
      g_txsch.last_fallback_anchor_ms = now;
      g_txsch.due_ms = now + (fast_rand32() % (TX_JITTER_MS + 1u));
      g_txsch.pending = 1;
    }
  }
}

/* -------------------------------------------------------------------------- */
int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_SPI1_Init();
  MX_SPI2_Init();
  MX_USART1_UART_Init();
  MX_USB_DEVICE_Init();
  MX_I2C2_Init();

  HAL_Delay(200);
  cdc_print("\r\n=== NodeA start ===\r\n");
  cdc_poll();

  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);

  ST7789_Init();
  TFT_InitLayout();

  Fan_Set(0);
  Heat_Set(0);
  Buzz_Set(0);
  Status_UpdateLine11();

  /* Flash init */
  W25Q_ForceSPI2_Mode0();
  W25Q_ReleasePowerDown();
  W25Q_Reset();
  g_flash_id = W25Q_ReadID();

  W25Q_EraseSector(FLASH_LOG_BASE_ADDR);
  g_log_next = FLASH_LOG_BASE_ADDR;

  cdc_printf("FlashID=0x%08lX\r\n", (unsigned long)g_flash_id);

  // seed jitter/backoff PRNG (sau khi co flash_id)
  prng_seed_hw();

  RS485_SetReceive();
  g_pzem.status = HAL_ERROR;

  g_rtc_ok = DS3231_Init_Check(&g_rtc_now);

  myLoRa = newLoRa();
  myLoRa.CS_port    = NSS_GPIO_Port;
  myLoRa.CS_pin     = NSS_Pin;
  myLoRa.reset_port = RST_GPIO_Port;
  myLoRa.reset_pin  = RST_Pin;
  myLoRa.DIO0_port  = DIO0_GPIO_Port;
  myLoRa.DIO0_pin   = DIO0_Pin;
  myLoRa.hSPIx      = &hspi1;

  LoRa_Config_Profile_JSON(&myLoRa);

  LoRa_reset(&myLoRa);
  HAL_Delay(5);
  g_ver = LoRa_read(&myLoRa, RegVersion);
  cdc_printf("SX1278 RegVersion=0x%02X\r\n", g_ver);

  if (g_ver != 0x12) {
    lcd_print20(TFT_ROW_1_TITLE, "ERR: RegVer!=0x12 ");
    cdc_print("ERR: RegVer!=0x12\r\n");
    while(1){ cdc_poll(); }
  }

  g_init = LoRa_init(&myLoRa);
  LoRa_setSyncWord(&myLoRa, 0x34);
  LoRa_SetRxSymbTimeout(&myLoRa, 0x3FF);

  if (g_init != LORA_OK) {
    lcd_print20(TFT_ROW_1_TITLE, "ERR: LoRa_init()  ");
    cdc_print("ERR: LoRa_init()\r\n");
    while(1){ cdc_poll(); }
  }

  LTX_ResetToIdle();
  TxSched_Init();

  (void)send_event_enqueue("BOOT", 0, "NodeA start");

  uint32_t last_1s = HAL_GetTick();

  while (1)
  {
    cdc_poll();

    // LoRa task chay lien tuc, khong block
    LoRa_Task();

    uint32_t now = HAL_GetTick();

    // vong 1 giay: doc cam bien + dieu khien + cap nhat TFT
    if (now - last_1s >= LOOP_1S_MS) {
      last_1s += LOOP_1S_MS;

      g_beat ^= 1;
      HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, g_beat ? GPIO_PIN_RESET : GPIO_PIN_SET);

      DHT_Task_UpdateLine9();

      if (!LoRa_IsBusyCritical()) {
        g_pzem = PZEM_ReadMeasurements();
      }

      (void)DS3231_ReadTime(&g_rtc_now);

      Control_Outputs();
      TFT_Update_RTC_Line();
      TFT_Update_PZEM_Lines();
    }

    // scheduler "lech pha + jitter" (goi moi vong lap)
    TxSched_Tick(now);
  }
}

/* Clock 72MHz + USB 48MHz */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState       = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL     = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) { Error_Handler(); }

  RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                                     |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) { Error_Handler(); }

  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection    = RCC_USBCLKSOURCE_PLL_DIV1_5;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) { Error_Handler(); }
}

void Error_Handler(void)
{
  __disable_irq();
  while (1) {}
}
