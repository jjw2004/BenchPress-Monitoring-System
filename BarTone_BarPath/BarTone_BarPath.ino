// BarTone 3.0 - Bench press bar path (dead reckoning)
//
// How to use:
//   1. Strap the stick firmly to the bar, with its long side along the bar
//      (on the sleeve or just inside the collar). It must not wobble or slide.
//   2. Turn it on with the bar sitting in the rack. It calibrates for 1 s.
//   3. Unrack, hold the bar at lockout, then do your reps.
//      PAUSE AT THE TOP for about half a second between reps - that's how it
//      knows one rep has finished and the next is starting.
//   4. After each rep it beeps and shows the bar speed, range of motion, and a
//      side view of the bar path (red = down, green = up).
//   5. Press A (front "M5" button) with the bar racked to start a new set.
//   Every rep is also sent over USB. Run bar_path_plot.py on a laptop to
//   see and save the paths.
//
// How it works:
//   - The gyroscope keeps track of which way the stick is facing, so we can
//     turn its acceleration readings into room directions and subtract gravity.
//   - Adding up acceleration gives velocity, and adding up velocity gives
//     position. On its own that drifts badly (an error of 1/100 g becomes about
//     20 cm after 2 s). But the bar is stopped at lockout and on the chest
//     during a pause, so at those moments we know the velocity is really 0.
//     Each rep is recorded, then corrected using those still moments.
//     See BarPath.h for the maths.
//   - The M5StickC Plus has no compass, so the stick can't tell which way the
//     room is facing. It doesn't need to: the bar runs side to side across the
//     lifter, so "level and at right angles to the bar" is the head-feet
//     direction. That gives a side view of the bar path.
//
// Limitations (worth mentioning in the write-up):
//   - Reps with no pause at the top run together and can't be split up.
//   - If the bar moves at a perfectly steady speed for 0.2 s, it looks the same
//     as being still to the sensor. The speed check below makes this unlikely.
//   - The up/down numbers are much more reliable than the horizontal ones,
//     because the bar only moves a few cm horizontally. Treat the horizontal
//     path as the shape of the J-curve, not exact cm.

#include <M5Unified.h>
#include "BarPath.h"

// We draw everything into this off-screen image first, then copy it to the
// screen in one go. That stops the screen flickering.
M5Canvas canvas(&M5.Display);

const float G = 9.80665f;          // 1 g in m/s^2
const float DEG2RAD = 0.0174533f;  // multiply degrees by this to get radians
const float RAD2DEG = 57.29578f;

// ---- How the stick is mounted: check these ----
// The stick's own axis that runs along the bar. On the M5StickC Plus the long
// side is Y. If the "check mounting" warning shows with the stick along the
// bar, this is wrong: try { 1, 0, 0 }.
const float BAR_AXIS[3] = { 0, 1, 0 };
// Which way counts as "towards the head" depends on which end of the bar the
// stick is on and which way round it is. If the J-curve comes out mirrored
// (the bottom of the rep is towards the head), change this to -1.
const float HEAD_SIGN = 1.0f;

// ---- Timing ----
const uint32_t STARTUP_CAL_US = 1000000;  // 1 s calibration with the bar racked at power-on
const uint32_t GET_READY_US   = 500000;   // 0.5 s hold-still after pressing A
const float SLICE_S           = 0.005f;   // store one sample every 5 ms (200 per second)
const float MAX_PAUSE_S       = 6.0f;     // a rep that sits still longer than this is abandoned
                                          // (e.g. a failed rep left on the safeties)

// ---- When is the bar "still"? ----
// All of these have to be true for STEADY_US in a row.
const float STEADY_ACCEL   = 0.05f;   // g, total acceleration within this of 1 g (just gravity)...
const float STEADY_GYRO    = 10.0f;   // deg/s, ...rotating slower than this...
const float STILL_MAX_V    = 0.25f;   // m/s, ...and the measured vertical speed is low.
                                      // This stops a slow, steady grind being mistaken for still.
const uint32_t STEADY_US   = 200000;  // 0.2 s

// ---- Calibration limits: if the bar moves more than this, calibration restarts ----
const float CAL_JUMP_ACCEL    = 0.10f;  // g, one reading jumping away from the average
const float CAL_JUMP_GYRO     = 10.0f;  // deg/s
const float CAL_MAX_ACCEL_STD = 0.03f;  // g, overall wobble across the whole second
const float CAL_MAX_GYRO_STD  = 2.0f;   // deg/s

// What the stick is currently doing
enum Mode {
  MODE_STARTUP,    // calibrating with the bar racked after power-on
  MODE_GET_READY,  // A pressed: hold still while it works out which way is down
  MODE_SET,        // tracking reps
};

// Messages shown on the bottom line for a couple of seconds
enum Msg {
  MSG_NONE,
  MSG_TOO_LONG,  // moved for over 8 s without stopping
  MSG_GAVE_UP,   // stopped mid-rep for too long
  MSG_BAD_REP,   // the numbers came out impossible
};

// The sensor is read in a separate task running on the ESP32's other CPU core,
// so it never misses readings while the screen is being drawn or the path is
// being sent over USB. This struct is how that task passes its results to loop().
struct Shared {
  Mode mode;
  bool calMoved;    // true if calibration had to restart because the bar moved
  int progress;     // calibration progress, 0-100 %
  int setNumber;    // which set we're on
  bool inRep;       // a rep is being recorded
  bool axisWarn;    // the stick doesn't seem to be lying along the bar
  float barTilt;    // how far the bar axis is from level, degrees
  Msg msg;          // latest message...
  uint32_t msgMs;   // ...and when it happened (millis)
  int repSeq;       // goes up by 1 every time a new rep is put in sharedRep
};
Shared shared = { MODE_STARTUP };
RepResult sharedRep;  // the latest finished rep
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;  // lock so both cores don't touch these at once

// ---------- Orientation maths (same as BarTone_MaxSpeed) ----------
// Orientation is stored as a quaternion q[4] = {w, x, y, z}: a compact way to
// describe any 3D rotation without the problems angles have when you flip over.

// Scale q so its length is 1 (rounding errors slowly stretch it otherwise)
void normalize(float q[4]) {
  float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  for (int i = 0; i < 4; i++) q[i] /= n;
}

// Work out the starting orientation from gravity alone: the rotation that
// turns the measured "down" direction into straight down (+Z = up).
void quatFromAccel(float q[4], float ax, float ay, float az) {
  float n = sqrtf(ax * ax + ay * ay + az * az);
  ax /= n; ay /= n; az /= n;
  if (az < -0.999f) {  // upside down: special case to avoid dividing by zero
    q[0] = 0; q[1] = 1; q[2] = 0; q[3] = 0;
    return;
  }
  q[0] = 1 + az; q[1] = ay; q[2] = -ax; q[3] = 0;
  normalize(q);
}

// Update the orientation using the gyro (Mahony filter).
// gx/gy/gz = rotation speed in rad/s, dt = time since last reading in seconds.
// If kp > 0, it also nudges the orientation towards what gravity says is down,
// which cancels out slow gyro drift. We only do that when the bar is still:
// during a rep the bar's own acceleration would confuse it.
void mahonyUpdate(float q[4], float gx, float gy, float gz,
                  float ax, float ay, float az, float kp, float dt) {
  float n = sqrtf(ax * ax + ay * ay + az * az);
  if (kp > 0 && n > 0) {
    ax /= n; ay /= n; az /= n;
    // Where we currently think "up" is, in the stick's own frame
    float vx = 2 * (q[1] * q[3] - q[0] * q[2]);
    float vy = 2 * (q[0] * q[1] + q[2] * q[3]);
    float vz = q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3];
    // The difference between that and the measured gravity becomes a small correction
    gx += kp * (ay * vz - az * vy);
    gy += kp * (az * vx - ax * vz);
    gz += kp * (ax * vy - ay * vx);
  }
  // Rotate q by the gyro reading over this time step
  gx *= 0.5f * dt; gy *= 0.5f * dt; gz *= 0.5f * dt;
  float a = q[0], b = q[1], c = q[2], d = q[3];
  q[0] += -b * gx - c * gy - d * gz;
  q[1] +=  a * gx + c * gz - d * gy;
  q[2] +=  a * gy - b * gz + d * gx;
  q[3] +=  a * gz + b * gy - c * gx;
  normalize(q);
}

// Turn a vector measured by the stick (its own tilted axes) into room axes
// (Z = straight up), using the current orientation.
void toWorld(const float q[4], const float in[3], float out[3]) {
  float w = q[0], x = q[1], y = q[2], z = q[3];
  out[0] = (1 - 2 * (y * y + z * z)) * in[0] + 2 * (x * y - w * z) * in[1] + 2 * (x * z + w * y) * in[2];
  out[1] = 2 * (x * y + w * z) * in[0] + (1 - 2 * (x * x + z * z)) * in[1] + 2 * (y * z - w * x) * in[2];
  out[2] = 2 * (x * z - w * y) * in[0] + 2 * (y * z + w * x) * in[1] + (1 - 2 * (x * x + y * y)) * in[2];
}

// ---------- Calibration (same as BarTone_MaxSpeed) ----------
// Averages the sensor readings over a short time. It also keeps track of how
// much they wobble, so we can tell if the bar moved and start again.

struct Calibrator {
  float sum[6], sq[6];  // running totals: accel x,y,z then gyro x,y,z
  int count;            // number of readings so far
  uint32_t startUs;     // when this calibration started

  void reset(uint32_t now) {
    memset(sum, 0, sizeof(sum));
    memset(sq, 0, sizeof(sq));
    count = 0;
    startUs = now;
  }
  // Average of reading i
  float mean(int i) { return sum[i] / count; }
  // How much reading i wobbles (standard deviation)
  float stdev(int i) {
    float m = mean(i);
    return sqrtf(fmaxf(sq[i] / count - m * m, 0));
  }
  // Add a reading. Returns false if it jumped too far from the average (bar moved).
  bool add(const float s[6], float jumpAccel, float jumpGyro) {
    if (count > 10) {
      for (int i = 0; i < 6; i++) {
        float limit = i < 3 ? jumpAccel : jumpGyro;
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

// ---------- Rep tracking (only used by the sensor task) ----------

BarPath rep;            // the rep currently being recorded (big, so kept off the task's stack)
RepResult finished;     // a finished rep, built here then copied into sharedRep

float q[4] = { 1, 0, 0, 0 };  // current orientation
float head[3] = { 1, 0, 0 };  // level direction towards the lifter's head, in room axes
bool steady = true;           // bar is still right now
uint32_t steadySince = 0;     // when it last started looking still
bool ignoring = false;        // moved for too long: ignore it until the bar is still again
float slice[3] = { 0, 0, 0 }; // the 5 ms slice being collected: velocity change (head, up), time
float stillTime = 0;          // how long the bar has been still for, s
float moveVz = 0;             // vertical speed since the bar last started moving, m/s (uncorrected)
int setNumber = 0;
int repNumber = 0;            // reps so far this set
float bestMcv = 0;            // fastest rep this set (mean concentric velocity), m/s
Msg msg = MSG_NONE;
uint32_t msgMs = 0;
bool axisWarn = false;
float barTilt = 0;

void showMsg(Msg m) {
  msg = m;
  msgMs = millis();
}

// Work out which level direction points towards the head: at right angles to
// the bar, and level with the floor. Done at the start of every rep, which also
// cancels out any slow drift in which way the stick thinks it's facing.
void workOutHeadDirection() {
  float bar[3];
  toWorld(q, BAR_AXIS, bar);
  float n = sqrtf(bar[0] * bar[0] + bar[1] * bar[1]);  // level part of the bar direction
  if (n < 0.3f) return;  // bar is nearly vertical?! Keep the old direction
  // "up" crossed with "along the bar" = level, at right angles to the bar
  head[0] = -bar[1] / n * HEAD_SIGN;
  head[1] =  bar[0] / n * HEAD_SIGN;
  head[2] = 0;
}

// Start a new set. m = average accel reading while the bar was still, in g.
void startSet(float mx, float my, float mz) {
  quatFromAccel(q, mx, my, mz);
  workOutHeadDirection();

  // Sanity check the mounting: the bar is level, so gravity should be at right
  // angles to BAR_AXIS. If not, the stick is on crooked or BAR_AXIS is wrong.
  float n = sqrtf(mx * mx + my * my + mz * mz);
  float along = (mx * BAR_AXIS[0] + my * BAR_AXIS[1] + mz * BAR_AXIS[2]) / n;
  barTilt = asinf(fminf(fabsf(along), 1.0f)) * RAD2DEG;
  axisWarn = barTilt > 30;

  rep.clear();
  steady = true;
  steadySince = micros() - STEADY_US - 1;
  ignoring = false;
  slice[0] = slice[1] = slice[2] = 0;
  stillTime = 0;
  moveVz = 0;
  setNumber++;
  repNumber = 0;
  bestMcv = 0;
  msg = MSG_NONE;
}

// Store the 5 ms slice we've been collecting
void storeSlice() {
  if (slice[2] <= 0) return;
  if (rep.full()) {
    // Moving for over 8 s without a pause: give up on this one
    rep.clear();
    ignoring = true;
    moveVz = 0;
    showMsg(MSG_TOO_LONG);
  } else {
    rep.add(slice[0], slice[1], slice[2], false);
  }
  slice[0] = slice[1] = slice[2] = 0;
}

// A rep has finished: work out the numbers and hand them to the screen code
void finishRep() {
  if (!rep.makeResult(finished)) {
    showMsg(MSG_BAD_REP);
    return;
  }
  repNumber++;
  finished.set = setNumber;
  finished.number = repNumber;
  if (finished.mcv > bestMcv) bestMcv = finished.mcv;
  finished.velLoss = bestMcv > 0 ? 100 * (1 - finished.mcv / bestMcv) : 0;

  portENTER_CRITICAL(&mux);
  sharedRep = finished;
  shared.repSeq++;
  portEXIT_CRITICAL(&mux);
  M5.Speaker.tone(2500, 60);
}

// The bar has just started moving
void onMoveStart() {
  moveVz = 0;
  if (rep.n == 0) {
    // Moving from lockout: maybe the start of a new rep
    workOutHeadDirection();
  } else if (rep.full()) {
    rep.clear();
    ignoring = true;
    showMsg(MSG_TOO_LONG);
  } else {
    // Moving again partway through a rep (e.g. after a pause on the chest):
    // remember how long it was still for
    rep.add(0, 0, stillTime, true);
  }
}

// The bar has just stopped moving
void onStill() {
  storeSlice();
  stillTime = 0;
  if (ignoring) {
    ignoring = false;
    rep.clear();
    return;
  }
  if (rep.n == 0) return;

  rep.integrate();
  float lowest = rep.minZ();
  if (lowest > -MIN_ROM) {
    // Never went down far enough to be a rep: unracking, racking, or adjusting.
    rep.clear();
  } else if (rep.lastZ() - lowest >= RETURN_FRACTION * -lowest) {
    // Went down and came back up: that's a rep
    finishRep();
    rep.clear();
  }
  // Otherwise it's stopped near the bottom (paused on the chest): keep recording
}

// ---------- Sensor task: runs on core 0, reads the IMU ~1000 times a second ----------

void imuTask(void*) {
  float bias[3] = { 0, 0, 0 };  // gyro reading when perfectly still (subtracted from every reading)
  float gScale = 1.0f;          // turns raw accel readings into g (fine-tuned at startup)
  Mode mode = MODE_STARTUP;
  bool calMoved = false;        // calibration restarted because the bar moved
  int progress = 0;
  Calibrator cal;
  uint32_t lastUs = micros();
  cal.reset(lastUs);

  for (;;) {
    M5.update();  // read the buttons

    // ---- Read the sensor ----
    M5.Imu.update();
    auto d = M5.Imu.getImuData();
    uint32_t now = micros();
    float dt = (now - lastUs) * 1e-6f;  // seconds since the last reading
    lastUs = now;
    if (dt > 0.05f) dt = 0.05f;         // guard against a long pause

    float a[3] = { d.accel.x * gScale, d.accel.y * gScale, d.accel.z * gScale };  // acceleration, g
    float g[3] = { d.gyro.x - bias[0], d.gyro.y - bias[1], d.gyro.z - bias[2] };  // rotation, deg/s
    float s[6] = { a[0], a[1], a[2], g[0], g[1], g[2] };

    // ---- A: new set (press it with the bar racked) ----
    if (mode != MODE_STARTUP && M5.BtnA.wasPressed()) {
      mode = MODE_GET_READY;
      calMoved = false;
      cal.reset(now);
      M5.Speaker.tone(2000, 50);
    }

    switch (mode) {

      // ---- Power-on: learn the gyro bias and the accel scale while racked ----
      case MODE_STARTUP:
        if (!cal.add(s, CAL_JUMP_ACCEL, CAL_JUMP_GYRO)) {
          cal.reset(now);  // moved: start again
          calMoved = true;
        } else if (now - cal.startUs >= STARTUP_CAL_US) {
          if (!cal.steady()) {
            cal.reset(now);  // too wobbly overall: start again
            calMoved = true;
          } else {
            // Whatever the gyro read while still is its error, so subtract it from now on
            for (int i = 0; i < 3; i++) bias[i] = cal.mean(3 + i);
            // Gravity should read exactly 1 g; scale the accel so it does
            float m = sqrtf(cal.mean(0) * cal.mean(0) + cal.mean(1) * cal.mean(1) + cal.mean(2) * cal.mean(2));
            gScale /= m;
            startSet(cal.mean(0) / m, cal.mean(1) / m, cal.mean(2) / m);
            mode = MODE_SET;
            calMoved = false;
            M5.Speaker.tone(3000, 150);
          }
        }
        progress = (now - cal.startUs) * 100 / STARTUP_CAL_US;
        break;

      // ---- A pressed: average gravity for 0.5 s to find which way is down ----
      case MODE_GET_READY:
        if (!cal.add(s, CAL_JUMP_ACCEL, CAL_JUMP_GYRO)) {
          cal.reset(now);  // moved: start again
          calMoved = true;
        } else if (now - cal.startUs >= GET_READY_US) {
          startSet(cal.mean(0), cal.mean(1), cal.mean(2));
          mode = MODE_SET;
          calMoved = false;
          M5.Speaker.tone(3000, 150);  // "go" beep
        }
        progress = (now - cal.startUs) * 100 / GET_READY_US;
        break;

      // ---- Tracking reps ----
      case MODE_SET: {
        float gyroMag = sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
        float an = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);  // total acceleration, g

        // Still = feeling only gravity, barely rotating, and not moving up or
        // down at speed, for STEADY_US in a row
        bool stillNow = fabsf(an - 1.0f) < STEADY_ACCEL && gyroMag < STEADY_GYRO
                        && fabsf(moveVz) < STILL_MAX_V;
        if (!stillNow) steadySince = now;
        bool wasSteady = steady;
        steady = (now - steadySince) > STEADY_US;

        // Update which way the stick is facing. When the bar is still, gravity
        // also corrects the tilt; while it's moving we trust the gyro alone.
        mahonyUpdate(q, g[0] * DEG2RAD, g[1] * DEG2RAD, g[2] * DEG2RAD,
                     a[0], a[1], a[2], steady ? 2.0f : 0.0f, dt);

        if (steady && !wasSteady) onStill();
        if (!steady && wasSteady) onMoveStart();

        if (steady) {
          stillTime += dt;
          if (rep.n > 0 && stillTime > MAX_PAUSE_S) {
            rep.clear();  // stopped mid-rep for ages: give up on it
            showMsg(MSG_GAVE_UP);
          }
        } else if (!ignoring) {
          // Convert acceleration to room axes and subtract gravity (1 g straight down)
          float w[3];
          toWorld(q, a, w);
          w[2] -= 1.0f;
          float dvUp = w[2] * G * dt;
          moveVz += dvUp;
          slice[0] += (w[0] * head[0] + w[1] * head[1]) * G * dt;  // towards the head
          slice[1] += dvUp;
          slice[2] += dt;
          if (slice[2] >= SLICE_S) storeSlice();
        }
        break;
      }
    }

    // ---- Hand the status to the screen code ----
    portENTER_CRITICAL(&mux);
    shared.mode = mode;
    shared.calMoved = calMoved;
    shared.progress = progress > 100 ? 100 : progress;
    shared.setNumber = setNumber;
    shared.inRep = rep.n > 0;
    shared.axisWarn = axisWarn;
    shared.barTilt = barTilt;
    shared.msg = msg;
    shared.msgMs = msgMs;
    portEXIT_CRITICAL(&mux);

    vTaskDelay(1);  // let other tasks run for a moment
  }
}

// ---------- USB output ----------
// One block per rep, easy to read with bar_path_plot.py or paste into a spreadsheet:
//   SET,<set>,<bar tilt deg>
//   REP,<set>,<rep>,<ROM cm>,<mean conc. velocity m/s>,<peak conc. velocity m/s>,
//       <down s>,<up s>,<pause s>,<horizontal at bottom cm>,<horizontal range cm>,<velocity loss %>
//   PATH,<set>,<rep>,<time s>,<horizontal cm (+ = towards head)>,<height cm (lockout = 0)>   (many lines)
//   END,<set>,<rep>

void sendRep(const RepResult& r) {
  Serial.printf("REP,%d,%d,%.1f,%.3f,%.3f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f\n",
                r.set, r.number, r.rom * 100, r.mcv, r.pcv, r.eccTime, r.concTime,
                r.pauseTime, r.hBottom * 100, r.hRange * 100, r.velLoss);
  for (int i = 0; i < r.nPts; i++) {
    Serial.printf("PATH,%d,%d,%.3f,%.2f,%.2f\n", r.set, r.number, r.t[i], r.h[i] * 100, r.z[i] * 100);
  }
  Serial.printf("END,%d,%d\n", r.set, r.number);
}

// ---------- Screen ----------

// Calibration screen: a title, a progress bar, and a warning if the bar moved
void drawProgress(const char* title, const char* subtitle, int progress, bool moved) {
  canvas.setTextColor(TFT_YELLOW);
  canvas.setTextSize(2);
  canvas.setCursor(20, 25);
  canvas.print(title);
  canvas.setTextSize(1);
  canvas.setTextColor(TFT_LIGHTGREY);
  canvas.setCursor(20, 47);
  canvas.print(subtitle);
  canvas.drawRect(20, 62, 200, 12, TFT_DARKGREY);
  canvas.fillRect(22, 64, 196 * progress / 100, 8, TFT_YELLOW);
  if (moved) {
    canvas.setTextColor(TFT_RED);
    canvas.setCursor(20, 85);
    canvas.print("Moved! Starting again...");
  }
}

// Side view of the bar path in the right-hand panel. Same scale both ways, so
// the shape is true to life. Red = lowering, green = pressing.
void drawPath(const RepResult& r) {
  const int X0 = 148, W = 92, H = 120;  // panel position and size (label underneath)
  canvas.drawRect(X0, 0, W, H, TFT_DARKGREY);
  canvas.setTextSize(1);
  canvas.setTextColor(TFT_DARKGREY);
  canvas.setCursor(X0 + 2, H + 4);
  canvas.print("<feet    head>");

  float hMin = 0, hMax = 0, zMin = 0, zMax = 0;
  for (int i = 0; i < r.nPts; i++) {
    hMin = fminf(hMin, r.h[i]); hMax = fmaxf(hMax, r.h[i]);
    zMin = fminf(zMin, r.z[i]); zMax = fmaxf(zMax, r.z[i]);
  }
  float spanH = fmaxf(hMax - hMin, 0.02f);
  float spanZ = fmaxf(zMax - zMin, 0.05f);
  float scale = fminf((W - 12) / spanH, (H - 12) / spanZ);  // pixels per metre
  float cx = X0 + W / 2 - (hMin + hMax) / 2 * scale;
  float top = 6;
  auto px = [&](int i) { return (int)(cx + r.h[i] * scale); };
  auto py = [&](int i) { return (int)(top + (zMax - r.z[i]) * scale); };

  for (int i = 1; i < r.nPts; i++) {
    canvas.drawLine(px(i - 1), py(i - 1), px(i), py(i), i <= r.bottomPt ? TFT_RED : TFT_GREEN);
  }
  canvas.fillCircle(px(0), py(0), 2, TFT_WHITE);  // lockout
}

void setup() {
  auto cfg = M5.config();
  cfg.serial_baudrate = 115200;    // M5Unified only starts USB serial if this is set
  M5.begin(cfg);
  M5.Display.setRotation(1);       // landscape, 240 x 135 pixels
  M5.Imu.setCalibration(0, 0, 0);  // turn off M5Unified's own auto-calibration; we do our own

  canvas.createSprite(M5.Display.width(), M5.Display.height());

  // Start the sensor task on core 0 (loop() runs on core 1)
  xTaskCreatePinnedToCore(imuTask, "imu", 8192, nullptr, 3, nullptr, 0);
}

// loop() draws the screen about 20 times a second, and sends each new rep over USB
void loop() {
  static RepResult last;   // the latest rep we've received
  static bool haveRep = false;
  static int seenSeq = 0;
  static int seenSet = 0;

  // Take a copy of the latest status from the sensor task
  Shared s;
  portENTER_CRITICAL(&mux);
  s = shared;
  bool newRep = s.repSeq != seenSeq;
  if (newRep) last = sharedRep;
  portEXIT_CRITICAL(&mux);

  if (s.mode == MODE_SET && s.setNumber != seenSet) {
    seenSet = s.setNumber;
    Serial.printf("SET,%d,%.1f\n", s.setNumber, s.barTilt);
  }
  if (newRep) {
    seenSeq = s.repSeq;
    haveRep = true;
    sendRep(last);
  }
  bool repThisSet = haveRep && last.set == s.setNumber;

  canvas.fillSprite(TFT_BLACK);

  switch (s.mode) {
    case MODE_STARTUP:
      drawProgress("Calibrating", "Leave the bar in the rack", s.progress, s.calMoved);
      break;

    case MODE_GET_READY:
      drawProgress("Hold still...", "New set starts after the beep", s.progress, s.calMoved);
      break;

    case MODE_SET:
      canvas.setTextSize(1);
      canvas.setTextColor(TFT_LIGHTGREY);
      canvas.setCursor(4, 2);
      canvas.printf("SET %d   REP %d", s.setNumber, repThisSet ? last.number : 0);

      if (!repThisSet) {
        canvas.setTextColor(TFT_WHITE);
        canvas.setTextSize(2);
        canvas.setCursor(4, 24);
        canvas.print("Unrack");
        canvas.setCursor(4, 44);
        canvas.print("and lift");
        canvas.setTextSize(1);
        canvas.setTextColor(TFT_LIGHTGREY);
        canvas.setCursor(4, 72);
        canvas.print("Pause at the top");
        canvas.setCursor(4, 82);
        canvas.print("between reps");
      } else {
        // Mean concentric velocity: the main velocity-based training number
        canvas.setTextColor(TFT_LIGHTGREY);
        canvas.setCursor(4, 16);
        canvas.print("MEAN SPEED UP");
        canvas.setTextColor(TFT_GREEN);
        canvas.setTextSize(4);
        canvas.setCursor(4, 26);
        canvas.printf("%.2f", last.mcv);
        canvas.setTextSize(1);
        canvas.print(" m/s");

        // Range of motion and velocity loss
        canvas.setTextColor(TFT_LIGHTGREY);
        canvas.setCursor(4, 62);
        canvas.print("ROM");
        canvas.setCursor(76, 62);
        canvas.print("LOSS");
        canvas.setTextSize(2);
        canvas.setTextColor(TFT_CYAN);
        canvas.setCursor(4, 72);
        canvas.printf("%dcm", (int)roundf(last.rom * 100));
        canvas.setTextColor(last.velLoss < 10 ? TFT_GREEN : last.velLoss < 20 ? TFT_YELLOW : TFT_RED);
        canvas.setCursor(76, 72);
        canvas.printf("%d%%", (int)roundf(last.velLoss));

        // Timings
        canvas.setTextSize(1);
        canvas.setTextColor(TFT_LIGHTGREY);
        canvas.setCursor(4, 96);
        canvas.printf("down %.1fs  up %.1fs", last.eccTime, last.concTime);
        canvas.setCursor(4, 106);
        canvas.printf("peak %.2fm/s", last.pcv);
        if (last.pauseTime > 0.05f) canvas.printf(" P%.1fs", last.pauseTime);

        drawPath(last);
      }

      // Status line at the bottom
      canvas.setTextSize(1);
      canvas.setCursor(4, 124);
      if (s.msg != MSG_NONE && millis() - s.msgMs < 2500) {
        canvas.setTextColor(TFT_RED);
        if (s.msg == MSG_TOO_LONG) canvas.print("No pause - rep lost");
        else if (s.msg == MSG_GAVE_UP) canvas.print("Stopped too long");
        else canvas.print("Sensor error - ignored");
      } else if (s.axisWarn) {
        canvas.setTextColor(TFT_ORANGE);
        canvas.print("Check mounting!");
      } else if (s.inRep) {
        canvas.setTextColor(TFT_YELLOW);
        canvas.print("Rep...");
      } else {
        canvas.setTextColor(TFT_DARKGREY);
        canvas.print("A: new set");
      }
      break;
  }

  canvas.pushSprite(0, 0);  // copy the finished image to the screen
  delay(50);
}
