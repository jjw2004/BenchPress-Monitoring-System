#include <M5Unified.h>

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);              // also starts Serial at 115200
  M5.Display.setRotation(1);  // landscape
  M5.Display.setTextSize(2);
}

void loop() {
  M5.update();

  float ax, ay, az, gx, gy, gz;
  M5.Imu.getAccel(&ax, &ay, &az);  // in g
  M5.Imu.getGyro(&gx, &gy, &gz);   // in degrees per second

  M5.Display.setCursor(0, 0);
  M5.Display.printf("BarTone\n");
  M5.Display.printf("aX %6.2f\n", ax);
  M5.Display.printf("aY %6.2f\n", ay);
  M5.Display.printf("aZ %6.2f\n", az);

  Serial.printf("%.3f,%.3f,%.3f,%.1f,%.1f,%.1f\n", ax, ay, az, gx, gy, gz);

  if (M5.BtnA.wasPressed()) {
    M5.Display.fillScreen(BLACK);
  }

  delay(50);
}
