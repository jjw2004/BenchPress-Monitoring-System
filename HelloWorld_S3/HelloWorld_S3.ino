// Hello World for the M5StickS3
// Shows "Hello World" on the screen and prints a counter over USB serial (115200 baud).
// Press button A to reset the counter.

#include <M5Unified.h>

int count = 0;

void setup() {
  auto cfg = M5.config();
  cfg.serial_baudrate = 115200;    // M5Unified only starts USB serial if this is set
  M5.begin(cfg);

  M5.Display.setRotation(1);       // landscape
  M5.Display.fillScreen(BLACK);
  M5.Display.setTextColor(GREEN, BLACK);
  M5.Display.setTextSize(3);
  M5.Display.setCursor(10, 20);
  M5.Display.println("Hello World");

  Serial.println("Hello World from the M5StickS3!");
}

void loop() {
  M5.update();

  if (M5.BtnA.wasPressed()) {
    count = 0;
    Serial.println("Button A pressed - counter reset");
  }

  Serial.printf("Hello World #%d\n", count);

  M5.Display.setTextSize(2);
  M5.Display.setCursor(10, 80);
  M5.Display.printf("Count: %-6d", count);

  count++;
  delay(1000);
}
