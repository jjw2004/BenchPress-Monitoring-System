// M5StickC PLUS factory test - ported to M5Unified (ESP32 core 3.x)
//
// This is M5Stack's original FactoryTest program (what comes on a new
// stick), rewritten so it compiles with the libraries you have installed:
//   - M5Unified instead of the old M5StickCPlus library
//   - ESP32 core 3.x versions of the IR (RMT) code
//   - M5Unified's microphone driver instead of the old I2S driver
//
// Screens (press A or B to go to the next one, power button restarts):
//   1. IMU - 3D box that tilts with the stick (accelerometer only)
//   2. RTC - clock from the BM8563 real-time clock chip
//   3. Mic - live spectrogram (sound frequencies over time) from the microphone
//   4. IR  - sends bytes from the IR LED on the top of the stick
//   5. BLE - Bluetooth LE server that sends a counter to your phone
//
// Left out from the original: the factory "test mode" (hold B at power-on),
// the I2C/battery self-check error screens and the SHT30 Grove sensor screen.
//
// Other files in this folder:
//   Icon.c   - pictures (icons) and the colour map for the spectrogram
//   fft.cpp  - Fast Fourier Transform: turns sound samples into frequencies
//
// Original: github.com/m5stack/M5StickC-Plus/tree/master/examples/FactoryTest

#include <M5Unified.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include "fft.h"

// 3D point/line types for the IMU cube screen. They're up here because the
// Arduino IDE adds function declarations near the top of the file, and
// those need these types to already exist.
typedef struct { double x, y, z; } point_3d_t;
typedef struct { point_3d_t start_point, end_point; } line_3d_t;
typedef struct { double x, y; } point_2d_t;

// ---------- Pictures stored in Icon.c ----------
extern const unsigned char ImageData[768];         // spectrogram colour map: 256 colours x RGB
extern const unsigned char error_48[4608];         // 48x48 icons, RGB565
extern const unsigned char icon_ir[4608];
extern const unsigned char icon_ble[4608];
extern const unsigned char icon_ble_disconnect[4608];

// Off-screen image: draw here, then push to the screen in one go (no flicker)
M5Canvas Disbuff(&M5.Display);

// ---------- Shared helpers ----------

// Copy the off-screen image to the screen
void Displaybuff() {
  Disbuff.pushSprite(0, 0);
}

// Returns true (with a beep) when A or B is pressed.
// The power button restarts the stick, like the original.
bool nextScreenPressed() {
  M5.update();
  if (M5.BtnPWR.wasClicked()) ESP.restart();
  if (M5.BtnA.wasPressed() || M5.BtnB.wasPressed()) {
    M5.Speaker.tone(4000, 60);
    delay(60);
    return true;
  }
  return false;
}

// Blink the red LED (GPIO 10, on when LOW) briefly every 5 s.
// The original used a hardware timer interrupt; a small task is simpler.
void ledTask(void*) {
  pinMode(10, OUTPUT);
  for (;;) {
    digitalWrite(10, LOW);   // on
    vTaskDelay(50);
    digitalWrite(10, HIGH);  // off
    vTaskDelay(4950);
  }
}

// =====================================================================
// 0. Colour bar intro (runs once at power-on)
// =====================================================================

void ColorBar() {
  float color_r, color_g, color_b;

  // Fade the whole screen blue -> red -> green -> blue
  for (int i = 0; i < 384; i = i + 4) {
    if (i < 128) {
      color_r = i * 2;
      color_g = 0;
      color_b = 255 - (i * 2);
    } else if (i < 256) {
      color_r = 255 - ((i - 128) * 2);
      color_g = (i - 128) * 2;
      color_b = 0;
    } else {
      color_r = 0;
      color_g = 255 - ((i - 256) * 2);
      color_b = (i - 256) * 2;
    }
    Disbuff.fillRect(0, 0, 240, 135, Disbuff.color565(color_r, color_g, color_b));
    Displaybuff();
  }

  // Four horizontal gradient bars: black->white, red->white, green->white, blue->white
  for (int i = 0; i < 4; i++) {
    switch (i) {
      case 0: color_r = 0;   color_g = 0;   color_b = 0;   break;
      case 1: color_r = 255; color_g = 0;   color_b = 0;   break;
      case 2: color_r = 0;   color_g = 255; color_b = 0;   break;
      case 3: color_r = 0;   color_g = 0;   color_b = 255; break;
    }
    for (int n = 0; n < 240; n++) {
      color_r = (color_r < 255) ? color_r + 1.0625 : 255U;
      color_g = (color_g < 255) ? color_g + 1.0625 : 255U;
      color_b = (color_b < 255) ? color_b + 1.0625 : 255U;
      Disbuff.drawLine(n, i * 33.75, n, (i + 1) * 33.75, Disbuff.color565(color_r, color_g, color_b));
    }
  }
  Displaybuff();
  delay(500);

  // Same bars fading to black the other way
  for (int i = 0; i < 4; i++) {
    switch (i) {
      case 0: color_r = 255; color_g = 255; color_b = 255; break;
      case 1: color_r = 255; color_g = 0;   color_b = 0;   break;
      case 2: color_r = 0;   color_g = 255; color_b = 0;   break;
      case 3: color_r = 0;   color_g = 0;   color_b = 255; break;
    }
    for (int n = 0; n < 240; n++) {
      color_r = (color_r > 2) ? color_r - 1.0625 : 0U;
      color_g = (color_g > 2) ? color_g - 1.0625 : 0U;
      color_b = (color_b > 2) ? color_b - 1.0625 : 0U;
      Disbuff.drawLine(239 - n, i * 33.75, 239 - n, (i + 1) * 33.75, Disbuff.color565(color_r, color_g, color_b));
    }
  }
  Displaybuff();
  delay(500);
}

// =====================================================================
// 1. IMU screen: a 3D cube that tilts with the stick
// =====================================================================
// Tilt comes from the accelerometer only (which way gravity points), so it
// shows pitch and roll but not yaw (turning flat on a table does nothing).

double r_rand = PI / 180;  // degrees -> radians

// Fixed viewing angles used to draw 3D onto the flat screen
double sin_alpha = sin(19.47 * PI / 180);
double cos_alpha = cos(19.47 * PI / 180);
double sin_gamma = sin(20.7 * PI / 180);
double cos_gamma = cos(20.7 * PI / 180);

// Project a 3D point onto a 2D plane (an "isometric"-style view)
bool point3Dto2D(point_3d_t* source, point_2d_t* point) {
  point->x = (source->x * cos_gamma) - (source->y * sin_gamma);
  point->y = -(source->x * sin_gamma * sin_alpha) - (source->y * cos_gamma * sin_alpha) + (source->z * cos_alpha);
  return true;
}

// Move (0,0) to the middle of the screen and flip Y so up is up
bool point2DToDisPoint(point_2d_t* point, uint8_t* x, uint8_t* y) {
  *x = point->x + 120;
  *y = 67 - point->y;
  return true;
}

// Draw one 3D line on the screen
bool printLine3D(M5Canvas* display, line_3d_t* line, uint32_t color) {
  uint8_t start_x, start_y, end_x, end_y;
  point_2d_t point;
  point3Dto2D(&line->start_point, &point);
  point2DToDisPoint(&point, &start_x, &start_y);
  point3Dto2D(&line->end_point, &point);
  point2DToDisPoint(&point, &end_x, &end_y);
  display->drawLine(start_x, start_y, end_x, end_y, color);
  return true;
}

// Rotate a point in place by x, y, z degrees.
// (Kept exactly as M5Stack wrote it, including that it reuses the already
//  updated value in the second line of each block.)
void RotatePoint(point_3d_t* point, double x, double y, double z) {
  if (x != 0) {
    point->y = point->y * cos(x * r_rand) - point->z * sin(x * r_rand);
    point->z = point->y * sin(x * r_rand) + point->z * cos(x * r_rand);
  }
  if (y != 0) {
    point->x = point->z * sin(y * r_rand) + point->x * cos(y * r_rand);
    point->z = point->z * cos(y * r_rand) - point->x * sin(y * r_rand);
  }
  if (z != 0) {
    point->x = point->x * cos(z * r_rand) - point->y * sin(z * r_rand);
    point->y = point->x * sin(z * r_rand) + point->y * cos(z * r_rand);
  }
}

// Rotate a point by x, y, z degrees into a new point
void RotatePoint(point_3d_t* point, point_3d_t* point_new, double x, double y, double z) {
  if (x != 0) {
    point_new->y = point->y * cos(x * r_rand) - point->z * sin(x * r_rand);
    point_new->z = point->y * sin(x * r_rand) + point->z * cos(x * r_rand);
  }
  if (y != 0) {
    point_new->x = point->z * sin(y * r_rand) + point->x * cos(y * r_rand);
    point_new->z = point->z * cos(y * r_rand) - point->x * sin(y * r_rand);
  }
  if (z != 0) {
    point_new->x = point->x * cos(z * r_rand) - point->y * sin(z * r_rand);
    point_new->y = point->x * sin(z * r_rand) + point->y * cos(z * r_rand);
  }
}

// The 12 edges of a cube from -1 to +1
line_3d_t rect[12] = {
  { { -1, -1, 1 }, { 1, -1, 1 } },   { { 1, -1, 1 }, { 1, 1, 1 } },
  { { 1, 1, 1 }, { -1, 1, 1 } },     { { -1, 1, 1 }, { -1, -1, 1 } },
  { { -1, -1, 1 }, { -1, -1, -1 } }, { { 1, -1, 1 }, { 1, -1, -1 } },
  { { 1, 1, 1 }, { 1, 1, -1 } },     { { -1, 1, 1 }, { -1, 1, -1 } },
  { { -1, -1, -1 }, { 1, -1, -1 } }, { { 1, -1, -1 }, { 1, 1, -1 } },
  { { 1, 1, -1 }, { -1, 1, -1 } },   { { -1, 1, -1 }, { -1, -1, -1 } },
};

void MPU6886Test() {
  float accX = 0, accY = 0, accZ = 0;

  double theta = 0, last_theta = 0;  // pitch, degrees
  double phi = 0, last_phi = 0;      // roll, degrees
  double alpha = 0.2;                // smoothing: 20% new reading, 80% old

  // Axis lines (red X, green Y, blue Z)
  line_3d_t x = { { 0, 0, 0 }, { 0, 0, 0 } };
  line_3d_t y = { { 0, 0, 0 }, { 0, 0, 0 } };
  line_3d_t z = { { 0, 0, 0 }, { 0, 0, 30 } };

  // Scale the cube up to 60 pixels across
  line_3d_t rect_source[12];
  line_3d_t rect_dis;
  for (int n = 0; n < 12; n++) {
    rect_source[n].start_point.x = rect[n].start_point.x * 30;
    rect_source[n].start_point.y = rect[n].start_point.y * 30;
    rect_source[n].start_point.z = rect[n].start_point.z * 30;
    rect_source[n].end_point.x = rect[n].end_point.x * 30;
    rect_source[n].end_point.y = rect[n].end_point.y * 30;
    rect_source[n].end_point.z = rect[n].end_point.z * 30;
  }

  while (true) {
    // Tilt angles from gravity
    M5.Imu.getAccel(&accX, &accY, &accZ);
    if ((accX < 1) && (accX > -1)) {
      theta = asin(-accX) * 57.295;
    }
    if (accZ != 0) {
      phi = atan(accY / accZ) * 57.295;
    }

    // Smooth out jitter
    theta = alpha * theta + (1 - alpha) * last_theta;
    phi = alpha * phi + (1 - alpha) * last_phi;

    // Angles in the bottom-left corner
    Disbuff.fillRect(0, 0, 240, 135, TFT_BLACK);
    Disbuff.setTextSize(1);
    Disbuff.setCursor(10, 115);
    Disbuff.printf("%.2f", theta);
    Disbuff.setCursor(10, 125);
    Disbuff.printf("%.2f", phi);
    delay(20);

    // Rotate the axis lines
    z.end_point.x = 0;
    z.end_point.y = 0;
    z.end_point.z = 60;
    RotatePoint(&z.end_point, theta, phi, 0);
    RotatePoint(&z.end_point, &x.end_point, -90, 0, 0);
    RotatePoint(&z.end_point, &y.end_point, 0, 90, 0);

    // Rotate and draw each cube edge
    for (int n = 0; n < 12; n++) {
      RotatePoint(&rect_source[n].start_point, &rect_dis.start_point, theta, phi, (double)0);
      RotatePoint(&rect_source[n].end_point, &rect_dis.end_point, theta, phi, (double)0);
      printLine3D(&Disbuff, &rect_dis, TFT_WHITE);
    }
    printLine3D(&Disbuff, &x, TFT_RED);
    printLine3D(&Disbuff, &y, TFT_GREEN);
    printLine3D(&Disbuff, &z, TFT_BLUE);

    Displaybuff();
    last_theta = theta;
    last_phi = phi;

    if (nextScreenPressed()) return;
  }
}

// =====================================================================
// 2. RTC screen: the time from the real-time clock chip
// =====================================================================
// The clock keeps running while the stick is off (it has its own tiny
// power supply), but on a new stick it may never have been set.

void DisplayRTC() {
  while (true) {
    auto time = M5.Rtc.getTime();

    Disbuff.fillRect(0, 0, 240, 135, TFT_BLACK);
    Disbuff.setTextSize(4);
    Disbuff.setTextColor(TFT_WHITE);
    Disbuff.setCursor(25, 50);
    Disbuff.printf("%02d:%02d:%02d", time.hours, time.minutes, time.seconds);

    // Title bar
    Disbuff.fillRect(0, 0, 240, 25, Disbuff.color565(20, 20, 20));
    Disbuff.setTextSize(2);
    Disbuff.drawString("BMP8563 RTC Time", 26, 5);
    Displaybuff();

    for (int i = 0; i < 10; i++) {  // ~100 ms, but keep checking the buttons
      if (nextScreenPressed()) return;
      delay(10);
    }
  }
}

// =====================================================================
// 3. Microphone screen: spectrogram
// =====================================================================
// Each column is one moment in time, newest on the right. Each row is a
// frequency (low at the bottom, high at the top). Colour = how loud.

const int FFT_SIZE = 1024;        // samples per chunk (~23 ms of sound)
const int SAMPLE_RATE = 44100;    // samples per second
int16_t micBuff[FFT_SIZE];
uint8_t fft_dis_buff[240][128];   // 240 columns x 128 frequency rows

void DisplayMicro() {
  // The buzzer and microphone can't run at the same time
  M5.Speaker.end();
  M5.Mic.begin();

  fft_config_t* real_fft_plan = fft_init(FFT_SIZE, FFT_REAL, FFT_FORWARD, NULL, NULL);
  memset(fft_dis_buff, 0, sizeof(fft_dis_buff));
  int posData = 0;  // which column is the newest

  while (true) {
    // Record one chunk of sound and wait for it to finish
    M5.Mic.record(micBuff, FFT_SIZE, SAMPLE_RATE);
    while (M5.Mic.isRecording()) delay(1);

    // Turn the samples into frequencies
    for (int n = 0; n < FFT_SIZE; n++) {
      real_fft_plan->input[n] = micBuff[n] * 2000.0f / 32768.0f;
    }
    fft_execute(real_fft_plan);

    // Store the loudness of the lowest 128 frequencies in the newest column
    for (int k = 1; k <= 128; k++) {
      float re = real_fft_plan->output[2 * k];
      float im = real_fft_plan->output[2 * k + 1];
      float mag = sqrtf(re * re + im * im);
      if (mag > 2000) mag = 2000;
      fft_dis_buff[posData][128 - k] = (uint8_t)(mag * 255 / 2000);
    }
    posData = (posData + 1) % 240;

    // Draw all columns, oldest on the left
    for (int y = 0; y < 128; y++) {
      for (int x = 0; x < 240; x++) {
        uint8_t level = fft_dis_buff[(posData + x) % 240][y];
        Disbuff.drawPixel(x, y, Disbuff.color565(ImageData[level * 3 + 0],
                                                 ImageData[level * 3 + 1],
                                                 ImageData[level * 3 + 2]));
      }
    }
    Disbuff.fillRect(0, 128, 240, 7, TFT_BLACK);
    Displaybuff();

    // Buttons (checked here instead of nextScreenPressed so we can
    // switch the buzzer back on before beeping)
    M5.update();
    if (M5.BtnPWR.wasClicked()) ESP.restart();
    if (M5.BtnA.wasPressed() || M5.BtnB.wasPressed()) break;
  }

  fft_destroy(real_fft_plan);
  M5.Mic.end();
  M5.Speaker.begin();
  M5.Speaker.tone(4000, 60);
  delay(60);
}

// =====================================================================
// 4. IR screen: send bytes from the IR LED
// =====================================================================
// Sends 20 bytes every 0.4 s like a slow serial port (about 2400 baud),
// on a 38 kHz carrier like a TV remote. You can see the IR LED flicker
// through a phone camera.

const int IR_PIN = 9;

bool InitIRTx() {
  digitalWrite(IR_PIN, HIGH);  // idle = off
  if (!rmtInit(IR_PIN, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 1000000)) return false;  // 1 tick = 1 us
  rmtSetCarrier(IR_PIN, true, false, 38000, 0.5);  // 38 kHz carrier while the output is LOW
  rmtSetEOT(IR_PIN, HIGH);                         // back to off when finished
  return true;
}

// Send bytes like a UART: start bit, 8 data bits (lowest first), stop bit
bool ir_uart_tx(const uint8_t* src, uint8_t len) {
  if (src == NULL) return false;

  const rmt_data_t bit0 = { 210, 1, 211, 1 };  // logical 0 (about 421 us per bit)
  const rmt_data_t bit1 = { 210, 0, 211, 0 };  // logical 1

  rmt_data_t* tx_buffer = (rmt_data_t*)malloc(sizeof(rmt_data_t) * 10 * len);
  if (tx_buffer == NULL) return false;

  rmt_data_t* pdest = tx_buffer;
  for (uint8_t ptr = 0; ptr < len; ptr++) {
    *pdest++ = bit0;  // start bit
    for (int i = 0; i < 8; i++) {
      *pdest++ = (src[ptr] & (1 << i)) ? bit1 : bit0;
    }
    *pdest++ = bit1;  // stop bit
  }

  rmtWrite(IR_PIN, tx_buffer, 10 * len, RMT_WAIT_FOR_EVER);
  free(tx_buffer);
  return true;
}

// Draw the counter with a little moving arrow animation
void printCounter(uint8_t value) {
  Disbuff.setTextSize(5);
  Disbuff.setCursor(12, 75);
  switch (value % 4) {
    case 0: Disbuff.printf("0x%02X>  ", value); break;
    case 1: Disbuff.printf("0x%02X>>", value); break;
    case 2: Disbuff.printf("0x%02X >>", value); break;
    case 3: Disbuff.printf("0x%02X  >", value); break;
  }
}

void DisIRSend() {
  uint8_t senddata[20] = { 0 };  // senddata[0] = counter that gets sent

  while (true) {
    Disbuff.fillRect(0, 0, 240, 135, TFT_BLACK);
    Disbuff.pushImage(180, 16, 48, 48, (uint16_t*)icon_ir);
    Disbuff.setTextColor(Disbuff.color565(180, 180, 180));
    Disbuff.setTextSize(3);
    Disbuff.setCursor(12, 20);
    Disbuff.printf("IR Send ");
    printCounter(senddata[0]);
    Displaybuff();

    // Every 4th frame, bump the counter and send
    senddata[1]++;
    if (senddata[1] > 3) {
      senddata[1] = 0;
      senddata[0]++;
      ir_uart_tx(senddata, 20);
    }

    for (int i = 0; i < 10; i++) {  // ~100 ms, but keep checking the buttons
      if (nextScreenPressed()) {
        Disbuff.setTextColor(TFT_WHITE);
        return;
      }
      delay(10);
    }
  }
}

// =====================================================================
// 5. BLE screen: Bluetooth LE server
// =====================================================================
// Connect with a phone app like nRF Connect. The stick shows up as
// "M5-xxxx". Subscribe to notifications on the first characteristic to
// receive the counter. Anything you write to the second one is printed
// to the Serial Monitor.

#define SERVICE_UUID           "1bc68b2a-f3e3-11e9-81b4-2a2ae2dbcce4"
#define CHARACTERISTIC_RX_UUID "1bc68da0-f3e3-11e9-81b4-2a2ae2dbcce4"  // stick -> phone (notify)
#define CHARACTERISTIC_TX_UUID "1bc68efe-f3e3-11e9-81b4-2a2ae2dbcce4"  // phone -> stick (write)

BLEServer* pServer = NULL;
BLEService* pService = NULL;
BLECharacteristic* pTxCharacteristic;
bool deviceConnected = false;
String blename;

// Called when a phone connects or disconnects
class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) override {
    deviceConnected = true;
  }
  void onDisconnect(BLEServer* pServer) override {
    deviceConnected = false;
    pServer->startAdvertising();  // let the phone reconnect
  }
};

// Called when the phone writes to the stick
class MyCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pCharacteristic) override {
    Serial.printf("BLE received: %s\n", pCharacteristic->getValue().c_str());
  }
};

bool InitBLEServer() {
  uint64_t chipid = ESP.getEfuseMac();
  blename = "M5-" + String((uint32_t)(chipid >> 32), HEX);

  BLEDevice::init(blename.c_str());
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());
  pService = pServer->createService(SERVICE_UUID);

  pTxCharacteristic = pService->createCharacteristic(CHARACTERISTIC_RX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pTxCharacteristic->addDescriptor(new BLE2902());

  BLECharacteristic* pRxCharacteristic = pService->createCharacteristic(CHARACTERISTIC_TX_UUID, BLECharacteristic::PROPERTY_WRITE);
  pRxCharacteristic->setCallbacks(new MyCallbacks());
  return true;
}

void DisPlayBLESend() {
  uint8_t senddata[2] = { 0 };

  pService->start();
  pServer->getAdvertising()->start();

  while (true) {
    Disbuff.fillRect(0, 0, 240, 135, TFT_BLACK);
    if (deviceConnected) {
      Disbuff.pushImage(180, 16, 48, 48, (uint16_t*)icon_ble);
      Disbuff.setTextColor(Disbuff.color565(180, 180, 180));
      Disbuff.setTextSize(3);
      Disbuff.setCursor(12, 20);
      Disbuff.printf("BLE Send\n");
      printCounter(senddata[0]);

      // Every 4th frame, bump the counter and notify the phone
      senddata[1]++;
      if (senddata[1] > 3) {
        senddata[1] = 0;
        senddata[0]++;
        pTxCharacteristic->setValue(senddata, 1);
        pTxCharacteristic->notify();
      }
    } else {
      Disbuff.setTextSize(2);
      Disbuff.setCursor(12, 20);
      Disbuff.setTextColor(TFT_RED);
      Disbuff.printf("BLE disconnect\n");
      Disbuff.setCursor(12, 45);
      Disbuff.setTextColor(Disbuff.color565(18, 150, 219));
      Disbuff.printf("Name:%s\n", blename.c_str());
      Disbuff.setCursor(12, 70);
      Disbuff.printf("UUID:1bc68b2a\n");
      Disbuff.pushImage(180, 16, 48, 48, (uint16_t*)icon_ble_disconnect);
    }
    Displaybuff();

    bool pressed = false;
    for (int i = 0; i < 10 && !pressed; i++) {  // ~100 ms, but keep checking the buttons
      pressed = nextScreenPressed();
      delay(10);
    }
    if (pressed) break;
  }

  Disbuff.setTextColor(TFT_WHITE);
  pServer->getAdvertising()->stop();
}

// =====================================================================

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);                  // starts the screen, IMU, RTC, buttons, buzzer and Serial (115200)
  M5.Display.setRotation(3);      // landscape, buttons on the right (same as the factory program)
  M5.Display.setBrightness(204);  // ~80%, like the original ScreenBreath(80)

  Disbuff.createSprite(240, 135);
  Disbuff.setSwapBytes(true);  // the icons in Icon.c are stored byte-swapped
  Disbuff.fillRect(0, 0, 240, 135, Disbuff.color565(10, 10, 10));
  Displaybuff();
  delay(500);

  ColorBar();

  InitIRTx();
  InitBLEServer();

  xTaskCreate(ledTask, "led", 2048, nullptr, 1, nullptr);
}

// Go through the screens in order, forever
void loop() {
  MPU6886Test();
  DisplayRTC();
  DisplayMicro();
  DisIRSend();
  DisPlayBLESend();
}
