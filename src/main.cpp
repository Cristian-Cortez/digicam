#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <TJpg_Decoder.h>
#include <vector>
#include <algorithm>
#include "esp_camera.h"
#include "img_converters.h"
#include "FS.h"
#include "SD_MMC.h"
#include "USB.h"
#include "USBMSC.h"

#include <pins.h>

SPIClass tftSPI(HSPI);
Adafruit_ILI9341 tft = Adafruit_ILI9341(&tftSPI, TFT_DC, TFT_CS, TFT_RST);

USBMSC msc;
bool usbDriveActive = false;

struct PhotoEntry {
  String path;
  time_t lastWrite;
  int seqNum;
  int dirOrder;
};

std::vector<PhotoEntry> photoList;
int nextPhotoNumber = 0;
bool sdReady = false;

bool inGalleryMode = false;
int currentViewIndex = -1;

// Extract numeric sequence from filenames like "/IMG_12.jpg" (-1 if none)
int extractSequenceNumber(const String& name) {
  int num = -1;
  bool foundDigit = false;
  for (size_t i = 0; i < name.length(); i++) {
    if (isDigit(name[i])) {
      if (!foundDigit) {
        num = 0;
        foundDigit = true;
      }
      num = (num * 10) + (name[i] - '0');
    } else if (foundDigit) {
      break;
    }
  }
  return num;
}

// Scan SD card and sort all JPEGs chronologically
void refreshPhotoList() {
  photoList.clear();
  nextPhotoNumber = 0;

  File root = SD_MMC.open("/");
  if (!root || !root.isDirectory()) return;

  int order = 0;
  File file = root.openNextFile();
  while (file) {
    if (!file.isDirectory()) {
      String fname = String(file.name());
      if (!fname.startsWith("/")) fname = "/" + fname;

      String lower = fname;
      lower.toLowerCase();
      // Ignore macOS hidden resource fork files (._IMG_0.jpg) and non-JPEGs
      if (!fname.startsWith("/._") && (lower.endsWith(".jpg") || lower.endsWith(".jpeg"))) {
        int seq = extractSequenceNumber(fname);
        if (seq >= nextPhotoNumber) {
          nextPhotoNumber = seq + 1;
        }
        photoList.push_back({fname, file.getLastWrite(), seq, order++});
      }
    }
    file = root.openNextFile();
  }
  root.close();

  // Sort chronologically:
  // 1. By valid timestamp if synced (> year 2020)
  // 2. Otherwise by sequence number (IMG_0 -> IMG_1 -> IMG_2...)
  // 3. Otherwise by FAT directory creation order
  std::sort(photoList.begin(), photoList.end(), [](const PhotoEntry& a, const PhotoEntry& b) {
    const time_t VALID_EPOCH = 1577836800; // Jan 1, 2020
    if (a.lastWrite > VALID_EPOCH && b.lastWrite > VALID_EPOCH && a.lastWrite != b.lastWrite) {
      return a.lastWrite < b.lastWrite;
    }
    if (a.seqNum >= 0 && b.seqNum >= 0 && a.seqNum != b.seqNum) {
      return a.seqNum < b.seqNum;
    }
    return a.dirOrder < b.dirOrder;
  });
}

// --- USB Mass Storage Callbacks ---
static int32_t onMscRead(uint32_t lba, uint32_t offset, void* buffer, uint32_t bufsize) {
  uint32_t secSize = SD_MMC.sectorSize();
  if (!secSize) return -1;

  for (uint32_t i = 0; i < bufsize / secSize; i++) {
    if (!SD_MMC.readRAW((uint8_t*)buffer + (i * secSize), lba + i)) {
      return -1;
    }
  }
  return bufsize;
}

static int32_t onMscWrite(uint32_t lba, uint32_t offset, uint8_t* buffer, uint32_t bufsize) {
  uint32_t secSize = SD_MMC.sectorSize();
  if (!secSize) return -1;

  for (uint32_t i = 0; i < bufsize / secSize; i++) {
    uint8_t blkBuf[secSize];
    memcpy(blkBuf, buffer + (i * secSize), secSize);
    if (!SD_MMC.writeRAW(blkBuf, lba + i)) {
      return -1;
    }
  }
  return bufsize;
}

static bool onMscStartStop(uint8_t power_condition, bool start, bool load_eject) {
  return true;
}

void startUsbDriveMode() {
  if (!sdReady || usbDriveActive) return;

  uint32_t secSize = SD_MMC.sectorSize();
  uint32_t numSectors = SD_MMC.numSectors();

  msc.vendorID("Freenove");
  msc.productID("S3 Cam SD");
  msc.productRevision("1.0");
  msc.onRead(onMscRead);
  msc.onWrite(onMscWrite);
  msc.onStartStop(onMscStartStop);
  msc.mediaPresent(true);
  msc.begin(numSectors, secSize);
  USB.begin();

  usbDriveActive = true;

  tft.fillScreen(ILI9341_BLACK);
  tft.setTextColor(ILI9341_CYAN);
  tft.setTextSize(2);
  tft.setCursor(16, 70);
  tft.println("USB Drive Mode");
  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(16, 105);
  tft.println("Open folder on PC to");
  tft.setCursor(16, 130);
  tft.println("view/copy photos.");
  tft.setTextColor(ILI9341_YELLOW);
  tft.setCursor(16, 170);
  tft.println("Eject on PC, then");
  tft.setCursor(16, 195);
  tft.println("reset to use camera.");
}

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

  refreshPhotoList();
  return true;
}

void displayPhoto(int index) {
  tft.fillScreen(ILI9341_BLACK);

  int totalPhotos = photoList.size();
  if (!sdReady || totalPhotos == 0 || index < 0 || index >= totalPhotos) {
    tft.setTextColor(ILI9341_YELLOW);
    tft.setTextSize(2);
    tft.setCursor(20, 110);
    tft.print("No photos on SD card");
    return;
  }

  String filename = photoList[index].path;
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

  // Overlay header with filename and chronological position
  tft.fillRect(0, 0, 320, 24, headerBg);
  tft.setTextColor(headerText);
  tft.setTextSize(2);
  tft.setCursor(8, 4);
  tft.printf("%s (%d/%d)", filename.c_str(), index + 1, totalPhotos);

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

  camera_fb_t *flushFb = esp_camera_fb_get();
  if (flushFb) esp_camera_fb_return(flushFb);

  camera_fb_t *fb = esp_camera_fb_get();
  String filename = "/IMG_" + String(nextPhotoNumber) + ".jpg";
  bool saved = false;

  if (fb) {
    uint8_t *jpgBuf = nullptr;
    size_t jpgLen = 0;

    bool converted = frame2jpg(fb, 80, &jpgBuf, &jpgLen);
    esp_camera_fb_return(fb);

    if (converted && jpgBuf && jpgLen > 0) {
      File file = SD_MMC.open(filename, FILE_WRITE);
      if (file) {
        size_t written = file.write(jpgBuf, jpgLen);
        file.close();
        if (written == jpgLen) {
          Serial.printf("Saved valid JPEG %s (%u bytes)\n", filename.c_str(), jpgLen);
          // Append new photo directly to the end of the chronological list
          photoList.push_back({filename, time(nullptr), nextPhotoNumber, (int)photoList.size()});
          nextPhotoNumber++;
          saved = true;
        }
      }
      free(jpgBuf);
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

  if (sdReady && digitalRead(BTN_LEFT_PIN) == LOW) {
    delay(40);
    if (digitalRead(BTN_LEFT_PIN) == LOW) {
      startUsbDriveMode();
      return;
    }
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
  if (usbDriveActive) {
    delay(50);
    return;
  }

  int totalPhotos = photoList.size();

  // 1. LEFT BUTTON: Jump to most recent image -> step backward
  if (isButtonPressed(BTN_LEFT_PIN)) {
    if (!inGalleryMode) {
      inGalleryMode = true;
      currentViewIndex = totalPhotos - 1;
    } else if (currentViewIndex > 0) {
      currentViewIndex--;
    }
    displayPhoto(currentViewIndex);
  }

  // 2. RIGHT BUTTON: Jump to previous image from camera -> step forward in gallery
  if (isButtonPressed(BTN_RIGHT_PIN)) {
    if (!inGalleryMode) {
      inGalleryMode = true;
      currentViewIndex = (totalPhotos >= 2) ? (totalPhotos - 2) : (totalPhotos - 1);
      displayPhoto(currentViewIndex);
    } else if (currentViewIndex < totalPhotos - 1) {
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

  // 4. LIVE VIEWFINDER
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