//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// hal
//*******************************************************

//-------------------------------------------------------
// ESP32 + SX126x (LLCC68 variant), 433 MHz, custom VTOL RX
//-------------------------------------------------------
// Single radio. SERIAL = MAVLink telemetry to flight controller (UARTB on P17/P16).
// OUT = SBus/CRSF channels out to FC on a separate UART pin.
// Single blue power LED, not driven by MCU.

// DEVICE_HAS_NO_DEBUG disabled for diagnostics - UARTF routed to USB-UART (UART0)
// Re-enable DEVICE_HAS_NO_DEBUG before deploying.
#define DEVICE_HAS_OUT


//-- UARTS
// UARTB = serial port (MAVLink uplink/downlink to FC) on Serial2 (GPIO16/17)
// UART  = out port (SBus to FC) on Serial1 (GPIO25)
// UARTF = debug port on Serial (GPIO1/3, USB) - DIAGNOSTIC, remove before deploy

#define UARTB_USE_SERIAL2 // dedicated UART, not USB-shared
#define UARTB_BAUD                RX_SERIAL_BAUDRATE
#define UARTB_USE_TX_IO           IO_P17
#define UARTB_USE_RX_IO           IO_P16
#define UARTB_TXBUFSIZE           RX_SERIAL_TXBUFSIZE
#define UARTB_RXBUFSIZE           RX_SERIAL_RXBUFSIZE

#define UART_USE_SERIAL1
#define UART_BAUD                 100000     // SBus baud
#define UART_USE_TX_IO            IO_P25
#define UART_USE_RX_IO            -1
#define UART_TXBUFSIZE            256

#define UARTF_USE_SERIAL // debug over USB-UART (UART0, GPIO1/3)
#define UARTF_BAUD                115200
#define UARTF_USE_TX_IO           IO_P1
#define UARTF_USE_RX_IO           IO_P3


//-- Out port (SBus to FC, inverted or normal handled by core)

void out_init_gpio(void) {}

void out_set_normal(void)
{
    gpio_matrix_out((gpio_num_t)UART_USE_TX_IO, U1TXD_OUT_IDX, false, false);
}

void out_set_inverted(void)
{
    gpio_matrix_out((gpio_num_t)UART_USE_TX_IO, U1TXD_OUT_IDX, true, false);
}


//-- SX1: SX126x (LLCC68) & SPI

#define SPI_CS_IO                 IO_P5
#define SPI_MISO                  IO_P19
#define SPI_MOSI                  IO_P23
#define SPI_SCK                   IO_P18
#define SPI_FREQUENCY             10000000L
#define SX_RESET                  IO_P22
#define SX_BUSY                   IO_P21
#define SX_DIO1                   IO_P4
#define SX_TX_EN                  IO_P26
#define SX_RX_EN                  IO_P27

// E220-400M30S has a 32MHz crystal on the SX1268's XTA/XTB pins.
// There is NO TCXO on this module - DIO3 is unconnected.
// Crystal mode is the only valid config; TCXO mode causes PA to overheat without transmitting.
// Confirmed via E220-400M30S User Manual v1.1.
#define SX_USE_CRYSTALOSCILLATOR

IRQHANDLER(void SX_DIO_EXTI_IRQHandler(void);)

void sx_init_gpio(void)
{
    gpio_init(SX_DIO1, IO_MODE_INPUT_ANALOG);
    gpio_init(SX_BUSY, IO_MODE_INPUT_PU);
    gpio_init(SX_TX_EN, IO_MODE_OUTPUT_PP_LOW);
    gpio_init(SX_RX_EN, IO_MODE_OUTPUT_PP_LOW);
    gpio_init(SX_RESET, IO_MODE_OUTPUT_PP_HIGH);
}

IRAM_ATTR bool sx_busy_read(void)
{
    return (gpio_read_activehigh(SX_BUSY)) ? true : false;
}

IRAM_ATTR void sx_amp_transmit(void)
{
    gpio_low(SX_RX_EN);
    gpio_high(SX_TX_EN);
}

IRAM_ATTR void sx_amp_receive(void)
{
    gpio_low(SX_TX_EN);
    gpio_high(SX_RX_EN);
}

void sx_dio_enable_exti_isr(void)
{
    attachInterrupt(SX_DIO1, SX_DIO_EXTI_IRQHandler, RISING);
}

void sx_dio_init_exti_isroff(void)
{
    detachInterrupt(SX_DIO1);
}

void sx_dio_exti_isr_clearflag(void) {}


//-- Button (none on RX)

void button_init(void) {}
IRAM_ATTR bool button_pressed(void) { return false; }


//-- LEDs
// Two discrete status LEDs: GPIO32 = red, GPIO33 = green. mLRS's dual-LED
// state machine drives them — red blink = no link, green blink = connected,
// both blink together = bind/passthrough. (Matches TX HAL convention.)

#define LED_RED                   IO_P32
#define LED_GREEN                 IO_P33

void leds_init(void)
{
    gpio_init(LED_RED,   IO_MODE_OUTPUT_PP_LOW);
    gpio_init(LED_GREEN, IO_MODE_OUTPUT_PP_LOW);
}

IRAM_ATTR void led_red_off(void)    { gpio_low(LED_RED); }
IRAM_ATTR void led_red_on(void)     { gpio_high(LED_RED); }
IRAM_ATTR void led_red_toggle(void) { gpio_toggle(LED_RED); }

IRAM_ATTR void led_green_off(void)    { gpio_low(LED_GREEN); }
IRAM_ATTR void led_green_on(void)     { gpio_high(LED_GREEN); }
IRAM_ATTR void led_green_toggle(void) { gpio_toggle(LED_GREEN); }


//-- POWER

#define POWER_GAIN_DBM            8  // E220-400M30S internal PA: 22 dBm chip -> 30 dBm radiated
#define POWER_SX126X_MAX          SX126X_POWER_22_DBM  // chip ceiling, driver clamps to this
#define POWER_USE_DEFAULT_RFPOWER_CALC

#define RFPOWER_DEFAULT           0  // index into rfpower_list, default = 50 mW (DEBUG: minimize heat risk while tuning TCXO)

// dbm = radiated power at the antenna (chip dbm + PA gain). The driver subtracts POWER_GAIN_DBM.
const rfpower_t rfpower_list[] = {
    { .dbm = POWER_17_DBM, .mW =   50 },  // chip ~9 dBm
    { .dbm = POWER_20_DBM, .mW =  100 },  // chip ~12 dBm
    { .dbm = POWER_23_DBM, .mW =  200 },  // chip ~15 dBm
    { .dbm = POWER_27_DBM, .mW =  500 },  // chip ~19 dBm
    { .dbm = POWER_30_DBM, .mW = 1000 },  // chip 22 dBm (max)
};
