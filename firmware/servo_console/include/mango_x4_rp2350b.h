#ifndef _BOARDS_MANGO_X4_RP2350B_H
#define _BOARDS_MANGO_X4_RP2350B_H

// For board detection
#define RASPBERRYPI_PICO2_W

// --- RP2350 VARIANT ---
#define PICO_RP2350B 1

// --- UART ---
#ifndef PICO_DEFAULT_UART
#define PICO_DEFAULT_UART 0
#endif
#ifndef PICO_DEFAULT_UART_TX_PIN
#define PICO_DEFAULT_UART_TX_PIN 28
#endif
#ifndef PICO_DEFAULT_UART_RX_PIN
#define PICO_DEFAULT_UART_RX_PIN 29
#endif

// --- I2C ---
#ifndef PICO_DEFAULT_I2C
#define PICO_DEFAULT_I2C 0
#endif
#ifndef PICO_DEFAULT_I2C_SDA_PIN
#define PICO_DEFAULT_I2C_SDA_PIN 10
#endif
#ifndef PICO_DEFAULT_I2C_SCL_PIN
#define PICO_DEFAULT_I2C_SCL_PIN 11
#endif

// --- SPI ---
#ifndef PICO_DEFAULT_SPI
#define PICO_DEFAULT_SPI 0
#endif
#ifndef PICO_DEFAULT_SPI_SCK_PIN
#define PICO_DEFAULT_SPI_SCK_PIN 22
#endif
#ifndef PICO_DEFAULT_SPI_TX_PIN
#define PICO_DEFAULT_SPI_TX_PIN 23
#endif
#ifndef PICO_DEFAULT_SPI_RX_PIN
#define PICO_DEFAULT_SPI_RX_PIN 20
#endif
#ifndef PICO_DEFAULT_SPI_CSN_PIN
#define PICO_DEFAULT_SPI_CSN_PIN 40
#endif

// --- Flash Configuration ---
// 記憶體 16MB 的容量定義
#ifndef PICO_FLASH_SIZE_BYTES
#define PICO_FLASH_SIZE_BYTES (16 * 1024 * 1024)
#endif

#define PICO_BOOT_STAGE2_CHOOSE_W25Q080 1

// 記憶體晶片型號
#ifndef PICO_BOOT_STAGE2_CHIP_SELECT
#define PICO_BOOT_STAGE2_CHIP_SELECT pico_flash_w25q128jv_2bit
#endif

#ifndef PICO_FLASH_SPI_CLKDIV
#define PICO_FLASH_SPI_CLKDIV 2
#endif

// 確保 PIO 支援高編號 GPIO
#ifndef PICO_PIO_USE_GPIO_BASE
#define PICO_PIO_USE_GPIO_BASE (1)
#endif

// --- CYW43 Driver Configuration ---
#define CYW43_USE_SPI (1)
#define CYW43_LWIP (1)
#define CYW43_GPIO (1)
#define CYW43_SPI_PIO (1)

#ifndef CYW43_WL_GPIO_COUNT
#define CYW43_WL_GPIO_COUNT 3
#endif

#ifndef CYW43_WL_GPIO_LED_PIN
#define CYW43_WL_GPIO_LED_PIN 0
#endif

#ifndef CYW43_WL_GPIO_SMPS_PIN
#define CYW43_WL_GPIO_SMPS_PIN 1
#endif

#ifndef CYW43_WL_GPIO_VBUS_PIN
#define CYW43_WL_GPIO_VBUS_PIN 2
#endif

#ifndef CYW43_USES_VSYS_PIN
#define CYW43_USES_VSYS_PIN 1
#endif

// GPIO 29 被 UART 佔用，沒拉此線可指定空閒腳，通常預設不定義 PICO_VSYS_PIN 就不會去讀）
// #define PICO_VSYS_PIN 29 

#ifndef PICO_RP2350_A4_SUPPORTED
#define PICO_RP2350_A4_SUPPORTED 1
#endif

#ifndef CYW43_PIN_WL_DYNAMIC
#define CYW43_PIN_WL_DYNAMIC 0
#endif

// RM2 網路晶片接腳定義
#define CYW43_PIN_WL_REG_ON     36u
#define CYW43_PIN_WL_DATA_OUT   37u
#define CYW43_PIN_WL_DATA_IN    37u
#define CYW43_PIN_WL_CLOCK      39u
#define CYW43_PIN_WL_CS         38u
// 因為官方設計這腳空接，所以設在 37u : data in, data out, irq
#define CYW43_PIN_WL_HOST_WAKE  37u 

#endif
