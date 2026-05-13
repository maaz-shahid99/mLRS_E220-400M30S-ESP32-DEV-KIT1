//*******************************************************
// Custom VTOL TX: ST7735 link-status display
//
// Renders connection state + per-line stats (RSSI, LQ, SNR, mode, power).
// Shares the SPI bus with the SX1268 LoRa module: each TFT touch
// detaches the DIO1 ISR, releases mLRS's persistent spiSimpleTransaction
// lock, talks to the TFT, then restores LoRa's SPI clock/mode and
// re-acquires for mLRS. Rate-limited to ~1 Hz and per-line dirty so
// it only hits the bus when something actually changes.
//*******************************************************
#ifndef TFT_STATUS_H
#define TFT_STATUS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void tft_status_init(void);
void tft_status_update(bool is_connected,
                       int8_t rssi_dbm,
                       uint8_t lq_pct,
                       int8_t snr_db,
                       const char* mode_str,
                       uint16_t power_mw);

#ifdef __cplusplus
}
#endif

#endif // TFT_STATUS_H
