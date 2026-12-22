// BarTone 2.1 - Pitch, roll and yaw with a 3D box
//
// Button A (front "M5"): set roll, pitch and yaw to 0 in the current position
// Button B (side):       recalibrate the gyro (keep the stick still for 1 s)
//
// Calibration restarts by itself if the stick moves, so put it down on a table.
// Yaw has no magnetometer to correct it, so it slowly drifts. Press A to re-zero.

#include <M5Unified.h>

M5Canvas canvas(&M5.Display);

const float DEG2RAD = 0.0174533f;
const float RAD2DEG = 57.2958f;
const int CAL_SAMPLES = 300;  // about 1 s of samples

// ---- Sensitivity: tweak these ----
const float GYRO_DEADBAND = 1.0f;  // deg/s, slower rotation than this is treated as noise
const float KP = 0.5f;             // how fast gravity pulls roll/pitch back (lower = calmer)
const float SMOOTHING = 0.2f;      // display smoothing, 0..1 (lower = smoother but laggier)

// Calibration is rejected (and restarts) if the stick moves more than this
const float CAL_JUMP_ACCEL    = 0.10f;  // g, a single reading jumping away from the average
const float CAL_JUMP_GYRO     = 10.0f;  // deg/s
const float CAL_MAX_ACCEL_STD = 0.03f;  // g, overall wobble
const float CAL_MAX_GYRO_STD  = 2.0f;   // deg/s

// Data the IMU task (core 0) hands to the display loop (core 1)
struct Shared {
  float q[4];  // orientation relative to the zero position
  bool calibrating;
  bool calMoved;
  int calProgress;
};
Shared shared = { { 1, 0, 0, 0 }, true, false, 0 };
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// ---------- Quaternion helpers ----------

void normalize(float q[4]) {
  float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  for (int i = 0; i < 4; i++) q[i] /= n;
}

// Orientation that maps the measured gravity direction onto +Z
void quatFromAccel(float q[4], float ax, float ay, float az) {
  float n = sqrtf(ax * ax + ay * ay + az * az);
  ax /= n; ay /= n; az /= n;
  if (az < -0.999f) {  // upside down
    q[0] = 0; q[1] = 1; q[2] = 0; q[3] = 0;
    return;
  }
  q[0] = 1 + az; q[1] = ay; q[2] = -ax; q[3] = 0;
  normalize(q);
}

// Mahony filter: gyro in rad/s, accel in any units. kp = how hard gravity corrects drift.
void mahonyUpdate(float q[4], float gx, float gy, float gz,
                  float ax, float ay, float az, float kp, float dt) {
  float n = sqrtf(ax * ax + ay * ay + az * az);
  if (kp > 0 && n > 0) {
    ax /= n; ay /= n; az /= n;
    float vx = 2 * (q[1] * q[3] - q[0] * q[2]);
    float vy = 2 * (q[0] * q[1] + q[2] * q[3]);
    float vz = q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3];
    gx += kp * (ay * vz - az * vy);
    gy += kp * (az * vx - ax * vz);
    gz += kp * (ax * vy - ay * vx);
  }
  gx *= 0.5f * dt; gy *= 0.5f * dt; gz *= 0.5f * dt;
  float a = q[0], b = q[1], c = q[2], d = q[3];
  q[0] += -b * gx - c * gy - d * gz;
  q[1] +=  a * gx + c * gz - d * gy;
  q[2] +=  a * gy - b * gz + d * gx;
  q[3] +=  a * gz + b * gy - c * gx;
  normalize(q);
}

// out = conj(ref) * q  (rotation from the zero position to now)
void relativeQuat(float out[4], const float ref[4], const float q[4]) {
  float a0 = ref[0], a1 = -ref[1], a2 = -ref[2], a3 = -ref[3];
  out[0] = a0 * q[0] - a1 * q[1] - a2 * q[2] - a3 * q[3];
  out[1] = a0 * q[1] + a1 * q[0] + a2 * q[3] - a3 * q[2];
  out[2] = a0 * q[2] - a1 * q[3] + a2 * q[0] + a3 * q[1];
  out[3] = a0 * q[3] + a1 * q[2] - a2 * q[1] + a3 * q[0];
}

// ---------- Calibration: average ~1 s of readings, start again if the stick moves ----------

struct Calibrator {
  float sum[6], sq[6];  // accel x,y,z then gyro x,y,z
  int count;

  void reset() {
    memset(sum, 0, sizeof(sum));
    memset(sq, 0, sizeof(sq));
    count = 0;
  }
  float mean(int i) { return sum[i] / count; }
  float stdev(int i) {
    float m = mean(i);
    return sqrtf(fmaxf(sq[i] / count - m * m, 0));
  }
  // Returns false if this reading jumps away from the average so far
  bool add(const float s[6]) {
    if (count > 10) {
      for (int i = 0; i < 6; i++) {
        float limit = i < 3 ? CAL_JUMP_ACCEL : CAL_JUMP_GYRO;
        if (fabsf(s[i] - mean(i)) > limit) return false;
      }
    }
    for (int i = 0; i < 6; i++) {
      sum[i] += s[i];
      sq[i] += s[i] * s[i];
    }
    count++;
    return true;
  }
  // Returns false if the readings wobbled too much overall
  bool steady() {
    for (int i = 0; i < 3; i++) if (stdev(i) > CAL_MAX_ACCEL_STD) return false;
    for (int i = 3; i < 6; i++) if (stdev(i) > CAL_MAX_GYRO_STD) return false;
    return true;
  }
};

// ---------- IMU task: reads the sensor ~1000 times a second ----------

void imuTask(void*) {
  float q[4] = { 1, 0, 0, 0 };
  float ref[4] = { 1, 0, 0, 0 };
  float bias[3] = { 0, 0, 0 };
  Calibrator cal;
  cal.reset();
  bool calibrating = true, calMoved = false;
  uint32_t lastUs = micros();

  for (;;) {
    M5.update();

    if (M5.BtnA.wasPressed() && !calibrating) {  // zero
      memcpy(ref, q, sizeof(q));
      M5.Speaker.tone(2000, 50);
    }
    if (M5.BtnB.wasPressed()) {  // recalibrate
      calibrating = true;
      calMoved = false;
      cal.reset();
      M5.Speaker.tone(1000, 50);
    }

    M5.Imu.update();
    auto d = M5.Imu.getImuData();
    uint32_t now = micros();
    float dt = (now - lastUs) * 1e-6f;
    lastUs = now;
    if (dt > 0.05f) dt = 0.05f;

    if (calibrating) {
      float s[6] = { d.accel.x, d.accel.y, d.accel.z, d.gyro.x, d.gyro.y, d.gyro.z };
      if (!cal.add(s)) {
        cal.reset();
        calMoved = true;
      } else if (cal.count >= CAL_SAMPLES) {
        if (!cal.steady()) {
          cal.reset();
          calMoved = true;
        } else {
          for (int i = 0; i < 3; i++) bias[i] = cal.mean(3 + i);
          quatFromAccel(q, cal.mean(0), cal.mean(1), cal.mean(2));
          memcpy(ref, q, sizeof(q));
          calibrating = false;
          calMoved = false;
          M5.Speaker.tone(3000, 80);
        }
      }
    } else {
      float ax = d.accel.x, ay = d.accel.y, az = d.accel.z;
      float gx = d.gyro.x - bias[0], gy = d.gyro.y - bias[1], gz = d.gyro.z - bias[2];
      if (sqrtf(gx * gx + gy * gy + gz * gz) < GYRO_DEADBAND) gx = gy = gz = 0;

      // Only trust gravity for correction when the stick isn't being shaken
      float an = sqrtf(ax * ax + ay * ay + az * az);
      float kp = fabsf(an - 1.0f) < 0.1f ? KP : 0.0f;
      mahonyUpdate(q, gx * DEG2RAD, gy * DEG2RAD, gz * DEG2RAD, ax, ay, az, kp, dt);
    }

    float rel[4];
    relativeQuat(rel, ref, q);
    portENTER_CRITICAL(&mux);
    memcpy(shared.q, rel, sizeof(rel));
    shared.calibrating = calibrating;
    shared.calMoved = calMoved;
    shared.calProgress = cal.count;
    portEXIT_CRITICAL(&mux);

    vTaskDelay(1);
  }
}

// ---------- Drawing ----------

// Rotate a point by R, then view it from slightly above and to the side
void project(const float R[3][3], float x, float y, float z, int& sx, int& sy) {
  float px = R[0][0] * x + R[0][1] * y + R[0][2] * z;
  float py = R[1][0] * x + R[1][1] * y + R[1][2] * z;
  float pz = R[2][0] * x + R[2][1] * y + R[2][2] * z;

  const float cA = cosf(35 * DEG2RAD), sA = sinf(35 * DEG2RAD);  // turn
  const float cE = cosf(25 * DEG2RAD), sE = sinf(25 * DEG2RAD);  // look down
  float x1 = px * cA - py * sA;
  float y1 = px * sA + py * cA;
  float up = pz * cE + y1 * sE;
  float depth = y1 * cE - pz * sE;

  float s = 5.0f / (5.0f + depth) * 30.0f;  // perspective + size
  sx = 67 + (int)(x1 * s);
  sy = 67 - (int)(up * s);
}

void drawBox(const float q[4]) {
  float w = q[0], x = q[1], y = q[2], z = q[3];
  float R[3][3] = {
    { 1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y) },
    { 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x) },
    { 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y) },
  };

  static const float V[8][3] = {
    { -1, -1, -1 }, { 1, -1, -1 }, { 1, 1, -1 }, { -1, 1, -1 },
    { -1, -1, 1 },  { 1, -1, 1 },  { 1, 1, 1 },  { -1, 1, 1 },
  };
  static const uint8_t E[12][2] = {
    { 0, 1 }, { 1, 2 }, { 2, 3 }, { 3, 0 }, { 4, 5 }, { 5, 6 },
    { 6, 7 }, { 7, 4 }, { 0, 4 }, { 1, 5 }, { 2, 6 }, { 3, 7 },
  };

  int px[8], py[8];
  for (int i = 0; i < 8; i++) project(R, V[i][0], V[i][1], V[i][2], px[i], py[i]);

  // Shade the top face (+Z) so you can tell which way is up
  canvas.fillTriangle(px[4], py[4], px[5], py[5], px[6], py[6], TFT_DARKGREY);
  canvas.fillTriangle(px[4], py[4], px[6], py[6], px[7], py[7], TFT_DARKGREY);
  for (auto& e : E) canvas.drawLine(px[e[0]], py[e[0]], px[e[1]], py[e[1]], TFT_WHITE);

  // Axes: X = roll (red), Y = pitch (green), Z = yaw (cyan)
  int cx, cy, ex, ey;
  project(R, 0, 0, 0, cx, cy);
  const char* names[3] = { "X", "Y", "Z" };
  const uint16_t cols[3] = { TFT_RED, TFT_GREEN, TFT_CYAN };
  for (int i = 0; i < 3; i++) {
    float a[3] = { 0, 0, 0 };
    a[i] = 1.7f;
    project(R, a[0], a[1], a[2], ex, ey);
    canvas.drawLine(cx, cy, ex, ey, cols[i]);
    canvas.setTextColor(cols[i]);
    canvas.setTextSize(1);
    canvas.setCursor(ex - 2, ey - 3);
    canvas.print(names[i]);
  }
}

void drawValue(int y, const char* label, float value, uint16_t color) {
  canvas.setTextSize(1);
  canvas.setTextColor(color);
  canvas.setCursor(140, y);
  canvas.print(label);
  canvas.setTextSize(2);
  canvas.setTextColor(TFT_WHITE);
  canvas.setCursor(140, y + 10);
  canvas.printf("%+5.0f", value);
}

void drawCalibrating(const char* title, int progress, bool moved) {
  canvas.setTextColor(TFT_YELLOW);
  canvas.setTextSize(2);
  canvas.setCursor(20, 35);
  canvas.print(title);
  canvas.drawRect(20, 62, 200, 12, TFT_DARKGREY);
  canvas.fillRect(22, 64, 196 * progress / CAL_SAMPLES, 8, TFT_YELLOW);
  if (moved) {
    canvas.setTextColor(TFT_RED);
    canvas.setTextSize(1);
    canvas.setCursor(20, 85);
    canvas.print("Moved! Starting again...");
  }
}

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  M5.Display.setRotation(1);  // landscape, 240 x 135
  M5.Imu.setCalibration(0, 0, 0);  // turn off M5Unified's auto-offset; we calibrate ourselves
  canvas.createSprite(M5.Display.width(), M5.Display.height());
  xTaskCreatePinnedToCore(imuTask, "imu", 8192, nullptr, 3, nullptr, 0);
}

void loop() {
  static float qs[4] = { 1, 0, 0, 0 };  // smoothed orientation for display

  Shared s;
  portENTER_CRITICAL(&mux);
  s = shared;
  portEXIT_CRITICAL(&mux);

  canvas.fillSprite(TFT_BLACK);

  if (s.calibrating) {
    drawCalibrating("Keep still...", s.calProgress, s.calMoved);
    memcpy(qs, s.q, sizeof(qs));
  } else {
    // Smooth towards the latest orientation so small jitters don't show
    float dot = qs[0] * s.q[0] + qs[1] * s.q[1] + qs[2] * s.q[2] + qs[3] * s.q[3];
    float sign = dot < 0 ? -1.0f : 1.0f;
    for (int i = 0; i < 4; i++) qs[i] += SMOOTHING * (sign * s.q[i] - qs[i]);
    normalize(qs);

    const float* q = qs;
    float roll  = atan2f(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2])) * RAD2DEG;
    float sp    = constrain(2 * (q[0] * q[2] - q[3] * q[1]), -1.0f, 1.0f);
    float pitch = asinf(sp) * RAD2DEG;
    float yaw   = atan2f(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3])) * RAD2DEG;

    drawBox(q);
    drawValue(4,  "ROLL  (X)", roll,  TFT_RED);
    drawValue(38, "PITCH (Y)", pitch, TFT_GREEN);
    drawValue(72, "YAW   (Z)", yaw,   TFT_CYAN);

    canvas.setTextSize(1);
    canvas.setTextColor(TFT_LIGHTGREY);
    canvas.setCursor(140, 112);
    canvas.print("A: zero");
    canvas.setCursor(140, 123);
    canvas.print("B: recalibrate");

    Serial.printf("%.1f,%.1f,%.1f\n", roll, pitch, yaw);
  }

  canvas.pushSprite(0, 0);
  delay(20);
}
