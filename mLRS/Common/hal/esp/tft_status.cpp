//*******************************************************
// Custom VTOL TX: ST7735 link-status display
// (see tft_status.h for the bus-sharing strategy)
//*******************************************************
#include "tft_status.h"

#include <Arduino.h>
#include <SPI.h>
#include <stdio.h>
#include <string.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>

// Must match tx-hal-custom-vtol.h
#define TFT_CS_PIN    15
#define TFT_DC_PIN    2
#define TFT_RST_PIN   12
#define LORA_DIO1_PIN 4
#define LORA_SPI_HZ   10000000L

// Layout (size 2 chars are 12x16 incl. inter-char gap)
#define HEADER_Y      2
#define HEADER_H      20
#define LABEL_X       2
#define VALUE_X       60   // value column starts here
#define VALUE_W       68   // value column width (clear region)
#define LINE_H        18
#define ROW_RSSI_Y    30
#define ROW_LQ_Y      (ROW_RSSI_Y + LINE_H)
#define ROW_SNR_Y     (ROW_LQ_Y   + LINE_H)
#define ROW_MODE_Y    (ROW_SNR_Y  + LINE_H)
#define ROW_PWR_Y     (ROW_MODE_Y + LINE_H)

extern "C" void SX_DIO_EXTI_IRQHandler(void);

static Adafruit_ST7735 tft(TFT_CS_PIN, TFT_DC_PIN, TFT_RST_PIN);
static bool tft_ready = false;
static uint32_t last_update_ms = 0;

// Cached last-rendered values (so we only redraw on change)
static int8_t  prev_connected = -1;
static int8_t  prev_rssi      = INT8_MIN;
static uint8_t prev_lq        = 0xFF;
static int8_t  prev_snr       = INT8_MIN;
static char    prev_mode[8]   = "";
static uint16_t prev_power    = 0xFFFF;

// SPI bus arbitration — see tft_status.h header comment.
static void bus_acquire_for_tft(void)
{
    detachInterrupt(LORA_DIO1_PIN);
    spiEndTransaction(SPI.bus());
}

static void bus_release_to_lora(void)
{
    SPI.setFrequency(LORA_SPI_HZ);
    SPI.setBitOrder(SPI_MSBFIRST);
    SPI.setDataMode(SPI_MODE0);
    spiSimpleTransaction(SPI.bus());
    attachInterrupt(LORA_DIO1_PIN, SX_DIO_EXTI_IRQHandler, RISING);
}

static void draw_header(bool is_connected)
{
    tft.fillRect(0, 0, 128, HEADER_H + HEADER_Y, is_connected ? ST77XX_GREEN : ST77XX_RED);
    tft.setTextColor(is_connected ? ST77XX_BLACK : ST77XX_WHITE);
    tft.setTextSize(2);
    tft.setCursor(is_connected ? 14 : 28, HEADER_Y + 2);
    tft.print(is_connected ? "CONNECTED" : "NO LINK");
}

static void draw_value(int16_t y, const char* val)
{
    tft.fillRect(VALUE_X, y, VALUE_W, 16, ST77XX_BLACK);
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(2);
    tft.setCursor(VALUE_X, y);
    tft.print(val);
}

static void draw_labels(void)
{
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(2);
    tft.setCursor(LABEL_X, ROW_RSSI_Y); tft.print("RSSI");
    tft.setCursor(LABEL_X, ROW_LQ_Y);   tft.print("LQ");
    tft.setCursor(LABEL_X, ROW_SNR_Y);  tft.print("SNR");
    tft.setCursor(LABEL_X, ROW_MODE_Y); tft.print("MODE");
    tft.setCursor(LABEL_X, ROW_PWR_Y);  tft.print("PWR");
}

void tft_status_init(void)
{
    bus_acquire_for_tft();

    // INITR_BLACKTAB is the most common 128x160 panel. If colours look
    // wrong (e.g. inverted, shifted), try INITR_GREENTAB or INITR_REDTAB.
    tft.initR(INITR_BLACKTAB);
    tft.setRotation(0);
    tft.fillScreen(ST77XX_BLACK);
    draw_header(false);
    draw_labels();

    bus_release_to_lora();

    tft_ready = true;
    prev_connected = -1;
    prev_rssi = INT8_MIN;
    prev_lq = 0xFF;
    prev_snr = INT8_MIN;
    prev_mode[0] = '\0';
    prev_power = 0xFFFF;
    last_update_ms = millis();
}

void tft_status_update(bool is_connected,
                       int8_t rssi_dbm,
                       uint8_t lq_pct,
                       int8_t snr_db,
                       const char* mode_str,
                       uint16_t power_mw)
{
    if (!tft_ready) return;

    uint32_t now = millis();
    if (now - last_update_ms < 1000) return; // 1 Hz cap
    last_update_ms = now;

    // Decide what changed before grabbing the bus
    bool need_header = (is_connected ? 1 : 0) != prev_connected;
    bool need_rssi   = rssi_dbm != prev_rssi;
    bool need_lq     = lq_pct   != prev_lq;
    bool need_snr    = snr_db   != prev_snr;
    bool need_mode   = strncmp(mode_str ? mode_str : "", prev_mode, sizeof(prev_mode)) != 0;
    bool need_power  = power_mw != prev_power;

    if (!(need_header || need_rssi || need_lq || need_snr || need_mode || need_power)) return;

    char buf[12];

    bus_acquire_for_tft();

    if (need_header) {
        draw_header(is_connected);
        prev_connected = is_connected ? 1 : 0;
    }
    if (need_rssi) {
        snprintf(buf, sizeof(buf), "%4d", (int)rssi_dbm);
        draw_value(ROW_RSSI_Y, buf);
        prev_rssi = rssi_dbm;
    }
    if (need_lq) {
        snprintf(buf, sizeof(buf), "%3u%%", (unsigned)lq_pct);
        draw_value(ROW_LQ_Y, buf);
        prev_lq = lq_pct;
    }
    if (need_snr) {
        snprintf(buf, sizeof(buf), "%4d", (int)snr_db);
        draw_value(ROW_SNR_Y, buf);
        prev_snr = snr_db;
    }
    if (need_mode) {
        draw_value(ROW_MODE_Y, mode_str ? mode_str : "?");
        strncpy(prev_mode, mode_str ? mode_str : "", sizeof(prev_mode) - 1);
        prev_mode[sizeof(prev_mode) - 1] = '\0';
    }
    if (need_power) {
        if (power_mw >= 1000) {
            snprintf(buf, sizeof(buf), "%u.%uW", power_mw / 1000, (power_mw % 1000) / 100);
        } else {
            snprintf(buf, sizeof(buf), "%umW", (unsigned)power_mw);
        }
        draw_value(ROW_PWR_Y, buf);
        prev_power = power_mw;
    }

    bus_release_to_lora();
}
