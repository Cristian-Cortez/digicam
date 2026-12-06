#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <TJpg_Decoder.h>
#include "esp_camera.h"
#include "img_converters.h"
#include "FS.h"
#include "SD_MMC.h"

#include <pins.h>

SPIClass tftSPI(HSPI);
Adafruit_ILI9341 tft = Adafruit_ILI9341(&tftSPI, TFT_DC, TFT_CS, TFT_RST);

int photoCount = 0;
bool sdReady = false;

bool inGalleryMode = false;
int currentViewIndex = -1;

// Push decoded JPEG blocks to the ILI9341 display in gallery mode
bool tft_output(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t* bitmap) {
  if (y >= tft.height()) return false;
  tft.drawRGBBitmap(x, y, bitmap, w, h);
  return true;
}

bool initCamera() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.grab_mode    = CAMERA_GRAB_LATEST;
  config.fb_location  = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;

  // Boot in RGB565 QVGA (320x240) — works natively on non-JPEG sensors
  config.pixel_format = PIXFORMAT_RGB565;
  config.frame_size   = FRAMESIZE_QVGA;
  config.fb_count     = 2;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x\n", err);
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s != nullptr) {
    s->set_brightness(s, 0);
    s->set_contrast(s, 0);
    s->set_saturation(s, 0);
  }
  return true;
}

bool initSDCard() {
  SD_MMC.setPins(SD_MMC_CLK, SD_MMC_CMD, SD_MMC_D0);
  if (!SD_MMC.begin("/sdcard", true)) {
    Serial.println("SD Card mount failed!");
    return false;
  }
  if (SD_MMC.cardType() == CARD_NONE) {
    Serial.println("No SD card attached.");
    return false;
  }

  while (true) {
    String path = "/IMG_" + String(photoCount) + ".jpg";
    if (!SD_MMC.exists(path)) {
      break;
    }
    photoCount++;
  }
  return true;
}

void displayPhoto(int index) {
  tft.fillScreen(ILI9341_BLACK);

  if (!sdReady || photoCount == 0 || index < 0 || index >= photoCount) {
    tft.setTextColor(ILI9341_YELLOW);
    tft.setTextSize(2);
    tft.setCursor(20, 110);
    tft.print("No photos on SD card");
    return;
  }

  String filename = "/IMG_" + String(index) + ".jpg";
  File file = SD_MMC.open(filename, FILE_READ);
  if (!file) {
    tft.setTextColor(ILI9341_RED);
    tft.setTextSize(2);
    tft.setCursor(20, 110);
    tft.print("Failed to open file");
    return;
  }

  size_t fileSize = file.size();
  uint8_t *jpgBuf = psramFound() ? (uint8_t *)ps_malloc(fileSize) : (uint8_t *)malloc(fileSize);
  if (!jpgBuf) {
    file.close();
    tft.setTextColor(ILI9341_RED);
    tft.setTextSize(2);
    tft.setCursor(20, 110);
    tft.print("RAM alloc failed");
    return;
  }

  file.read(jpgBuf, fileSize);
  file.close();

  // Saved photos are QVGA (320x240) — scale 1 fills the screen cleanly
  TJpgDec.setJpgScale(1);
  JRESULT res = TJpgDec.drawJpg(0, 0, jpgBuf, fileSize);
  free(jpgBuf);

  if (res != JDR_OK) {
    tft.setTextColor(ILI9341_RED);
    tft.setTextSize(2);
    tft.setCursor(20, 110);
    tft.printf("JPG Decode Err: %d", res);
  }

  uint16_t headerBg   = tft.color565(0xB1, 0xB1, 0x8A);
  uint16_t headerText = tft.color565(0x29, 0x2A, 0x2D);

  // Overlay header with filename and index
  tft.fillRect(0, 0, 320, 24, headerBg);
  tft.setTextColor(headerText);
  tft.setTextSize(2);
  tft.setCursor(8, 4);
  tft.printf("%s (%d/%d)", filename.c_str(), index + 1, photoCount);

  // Footer hint
  tft.fillRect(0, 218, 320, 22, ILI9341_DARKGREY);
  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(1);
  tft.setCursor(12, 225);
  tft.print("< OLDER      [SHUTTER: CAMERA]      NEWER >");
}

void takePhoto() {
  if (!sdReady) {
    tft.fillRect(0, 0, 320, 28, ILI9341_RED);
    tft.setTextColor(ILI9341_WHITE);
    tft.setTextSize(2);
    tft.setCursor(10, 6);
    tft.print("ERROR: No SD Card!");
    delay(1000);
    return;
  }

  tft.fillScreen(ILI9341_WHITE);

  // Flush 1 stale frame so we capture the current view
  camera_fb_t *flushFb = esp_camera_fb_get();
  if (flushFb) esp_camera_fb_return(flushFb);

  camera_fb_t *fb = esp_camera_fb_get();
  String filename = "/IMG_" + String(photoCount) + ".jpg";
  bool saved = false;

  if (fb) {
    uint8_t *jpgBuf = nullptr;
    size_t jpgLen = 0;

    // Encode raw RGB565 frame into a real JPEG in software (quality 80)
    bool converted = frame2jpg(fb, 80, &jpgBuf, &jpgLen);
    esp_camera_fb_return(fb);

    if (converted && jpgBuf && jpgLen > 0) {
      File file = SD_MMC.open(filename, FILE_WRITE);
      if (file) {
        size_t written = file.write(jpgBuf, jpgLen);
        file.close();
        if (written == jpgLen) {
          Serial.printf("Saved valid JPEG %s (%u bytes)\n", filename.c_str(), jpgLen);
          photoCount++;
          saved = true;
        }
      }
      free(jpgBuf); // Must free buffer allocated by frame2jpg()
    } else {
      Serial.println("frame2jpg conversion failed");
    }
  }

  tft.fillRect(0, 0, 320, 28, saved ? ILI9341_DARKGREEN : ILI9341_RED);
  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);
  tft.setCursor(10, 6);
  tft.print(saved ? ("Saved: " + filename) : "Save Failed!");
  delay(700);
}

bool isButtonPressed(uint8_t pin) {
  if (digitalRead(pin) == LOW) {
    delay(35);
    if (digitalRead(pin) == LOW) {
      while (digitalRead(pin) == LOW) {
        delay(10);
      }
      return true;
    }
  }
  return false;
}

void setup() {
  Serial.begin(115200);
  pinMode(SHUTTER_PIN, INPUT_PULLUP);
  pinMode(BTN_LEFT_PIN, INPUT_PULLUP);
  pinMode(BTN_RIGHT_PIN, INPUT_PULLUP);

  tftSPI.begin(TFT_SCLK, TFT_MISO, TFT_MOSI, TFT_CS);
  tft.begin(40000000);
  tft.setRotation(1);
  tft.fillScreen(ILI9341_BLACK);
  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);
  tft.setCursor(10, 10);
  tft.println("Starting Camera...");

  TJpgDec.setSwapBytes(false);
  TJpgDec.setCallback(tft_output);

  sdReady = initSDCard();
  if (!sdReady) {
    tft.setTextColor(ILI9341_YELLOW);
    tft.setCursor(10, 35);
    tft.println("No SD Card detected");
    delay(1500);
  }

  if (!initCamera()) {
    tft.fillScreen(ILI9341_RED);
    tft.setTextColor(ILI9341_WHITE);
    tft.setCursor(10, 10);
    tft.println("Camera Init Failed!");
    while (true) delay(1000);
  }
}

void loop() {
  // 1. LEFT BUTTON: Jump to most recent image -> step backward
  if (isButtonPressed(BTN_LEFT_PIN)) {
    if (!inGalleryMode) {
      inGalleryMode = true;
      currentViewIndex = photoCount - 1;
    } else if (currentViewIndex > 0) {
      currentViewIndex--;
    }
    displayPhoto(currentViewIndex);
  }

  // 2. RIGHT BUTTON: Jump to previous image from camera -> step forward in gallery
  if (isButtonPressed(BTN_RIGHT_PIN)) {
    if (!inGalleryMode) {
      inGalleryMode = true;
      currentViewIndex = (photoCount >= 2) ? (photoCount - 2) : (photoCount - 1);
      displayPhoto(currentViewIndex);
    } else if (currentViewIndex < photoCount - 1) {
      currentViewIndex++;
      displayPhoto(currentViewIndex);
    }
  }

  // 3. SHUTTER BUTTON: Exit gallery mode OR take a photo
  if (isButtonPressed(SHUTTER_PIN)) {
    if (inGalleryMode) {
      inGalleryMode = false;
      camera_fb_t *flushFb = esp_camera_fb_get();
      if (flushFb) esp_camera_fb_return(flushFb);
    } else {
      takePhoto();
    }
  }

  // 4. LIVE VIEWFINDER (Fast raw RGB565 stream)
  if (!inGalleryMode) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (fb) {
      uint16_t *pixels = (uint16_t *)fb->buf;
      size_t pixelCount = fb->width * fb->height;
      for (size_t i = 0; i < pixelCount; i++) {
        pixels[i] = __builtin_bswap16(pixels[i]);
      }
      tft.drawRGBBitmap(0, 0, pixels, fb->width, fb->height);
      esp_camera_fb_return(fb);
    }
  } else {
    delay(20);
  }
}