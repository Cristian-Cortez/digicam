#ifndef PINS_H
#define PINS_H

// --- Physical Shutter Button ---
#define SHUTTER_PIN 1
#define BTN_LEFT_PIN 47
#define BTN_RIGHT_PIN 2

// --- ILI9341 Display Pins ---
#define TFT_CS   21
#define TFT_DC   14
#define TFT_RST  3
#define TFT_MOSI 41
#define TFT_SCLK 42
#define TFT_MISO -1

// --- Freenove ESP32-S3-WROOM Onboard microSD Pins (1-bit SDMMC) ---
#define SD_MMC_CMD 38
#define SD_MMC_CLK 39
#define SD_MMC_D0  40

// --- Freenove ESP32-S3-WROOM OV2640 Camera Pins ---
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  15
#define SIOD_GPIO_NUM  4
#define SIOC_GPIO_NUM  5
#define Y9_GPIO_NUM    16
#define Y8_GPIO_NUM    17
#define Y7_GPIO_NUM    18
#define Y6_GPIO_NUM    12
#define Y5_GPIO_NUM    10
#define Y4_GPIO_NUM    8
#define Y3_GPIO_NUM    9
#define Y2_GPIO_NUM    11
#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM  7
#define PCLK_GPIO_NUM  13

#endif