// BarPath.h - turns one rep's worth of acceleration into a bar path.
//
// There is no M5 / Arduino code in here on purpose, so the maths can also be
// compiled and tested on a laptop with made-up data.
//
// The idea (dead reckoning with "zero velocity updates"):
//   - The sensor task stores how much the bar's velocity changed in each 5 ms
//     slice of the rep (vertical, and horizontally towards the lifter's head).
//   - Adding those up gives velocity; adding velocity up gives position.
//   - Small sensor errors make this drift. But in a bench press we KNOW the bar
//     is stopped at certain moments: at lockout, and on the chest during a pause.
//     So every time the bar is still, its velocity must be 0. Whatever velocity
//     is left over at that point is drift, and we take it back out, spread
//     evenly over that movement.
//   - The bar also finishes the rep back at lockout, where it started. So any
//     leftover position at the end is drift too, and is spread out the same way.

#pragma once
#include <math.h>

const int MAX_SAMPLES = 1600;  // 8 s of movement at 200 samples per second
const int PATH_EVERY  = 4;     // keep every 4th sample for the path we send/draw (50 per second)
const int MAX_POINTS  = MAX_SAMPLES / PATH_EVERY + 3;

const float MIN_ROM         = 0.12f;  // m, the bar must go down at least this far to count as a rep
const float RETURN_FRACTION = 0.75f;  // ...and come back up at least this much of the way
const float V_MOVING        = 0.03f;  // m/s, slower than this is "not moving" (when timing up/down)
const float MAX_ROM         = 0.90f;  // m, more than this is impossible on a bench: sensor error
const float MAX_PCV         = 3.00f;  // m/s, faster than any bench press: sensor error

// The bar locks out over the shoulders at the start and end of every rep, so
// we also force the horizontal position back to where it started. This removes
// horizontal drift, but it also hides any real difference between where the
// rep started and finished. Set to false to see the raw horizontal end point.
const bool CLOSE_HORIZONTAL = true;

// One 5 ms slice of movement
struct Sample {
  float dvH;  // change in horizontal velocity (+ = towards the head) during this slice, m/s
  float dvZ;  // change in vertical velocity (+ = up), m/s
  float dt;   // how long this slice lasted, s
  bool gap;   // true = the bar was held still for dt seconds (e.g. paused on the chest)
};

// Everything we work out about one finished rep
struct RepResult {
  int set, number;    // which set, which rep in that set
  float rom;          // range of motion: lockout down to the lowest point, m
  float mcv;          // mean concentric velocity: average speed on the way up, m/s
  float pcv;          // peak concentric velocity: fastest speed on the way up, m/s
  float eccTime;      // time spent lowering the bar, s
  float concTime;     // time spent pressing it up, s
  float pauseTime;    // time held still mid-rep (paused on the chest), s
  float hBottom;      // horizontal position at the bottom, relative to lockout, m (+ = towards head)
  float hRange;       // how far the bar moved horizontally in total, m
  float velLoss;      // how much slower this rep was than the fastest rep in the set, %
  int nPts;           // number of points in the path below
  int bottomPt;       // which point is the bottom of the rep
  float t[MAX_POINTS], h[MAX_POINTS], z[MAX_POINTS];  // the bar path: time (s), horizontal (m), height (m)
};

struct BarPath {
  Sample s[MAX_SAMPLES];
  int n = 0;
  // Worked out by integrate()
  float vH[MAX_SAMPLES], vZ[MAX_SAMPLES];  // velocity, m/s
  float pH[MAX_SAMPLES], pZ[MAX_SAMPLES];  // position relative to lockout, m

  bool full() const { return n >= MAX_SAMPLES; }
  void clear() { n = 0; }

  void add(float dvH, float dvZ, float dt, bool gap) {
    if (full()) return;
    s[n].dvH = dvH;
    s[n].dvZ = dvZ;
    s[n].dt = dt;
    s[n].gap = gap;
    n++;
  }

  // Velocity and position for every sample so far.
  // Only call this when the bar is still (so the last movement has ended).
  void integrate() {
    // ---- Velocity, one movement at a time ----
    // A "movement" is the run of samples between two still moments (gaps).
    int a = 0;
    while (a < n) {
      if (s[a].gap) { vH[a] = vZ[a] = 0; a++; continue; }
      int b = a;
      float vh = 0, vz = 0, T = 0;
      while (b < n && !s[b].gap) {
        vh += s[b].dvH;
        vz += s[b].dvZ;
        T += s[b].dt;
        vH[b] = vh;
        vZ[b] = vz;
        b++;
      }
      // The bar was still at both ends of this movement, so its velocity
      // should be back to exactly 0. Whatever is left (vh, vz) is drift from
      // small sensor errors. Assume it built up evenly over time and remove it.
      float t = 0;
      for (int k = a; k < b; k++) {
        t += s[k].dt;
        vH[k] -= vh * t / T;
        vZ[k] -= vz * t / T;
      }
      a = b;
    }

    // ---- Position: add up velocity x time (trapezoid rule) ----
    float ph = 0, pz = 0, lastVh = 0, lastVz = 0;
    for (int k = 0; k < n; k++) {
      if (s[k].gap) {
        lastVh = lastVz = 0;  // still: position doesn't change
      } else {
        ph += 0.5f * (lastVh + vH[k]) * s[k].dt;
        pz += 0.5f * (lastVz + vZ[k]) * s[k].dt;
        lastVh = vH[k];
        lastVz = vZ[k];
      }
      pH[k] = ph;
      pZ[k] = pz;
    }
  }

  // Lowest height so far (call integrate() first)
  float minZ() const {
    float m = 0;
    for (int k = 0; k < n; k++) if (pZ[k] < m) m = pZ[k];
    return m;
  }
  // Height right now (call integrate() first)
  float lastZ() const { return n > 0 ? pZ[n - 1] : 0; }

  // The rep is finished: tidy up the path and work out the numbers.
  // Returns false if the result is impossible (sensor error).
  bool makeResult(RepResult& r) {
    if (n == 0) return false;
    integrate();

    // ---- The bar ended back at lockout, so remove any leftover position ----
    // Spread over the time the bar was moving (it can't drift while still).
    float moving = 0;
    for (int k = 0; k < n; k++) if (!s[k].gap) moving += s[k].dt;
    if (moving <= 0) return false;
    float zEnd = pZ[n - 1], hEnd = pH[n - 1], t = 0;
    for (int k = 0; k < n; k++) {
      if (!s[k].gap) t += s[k].dt;
      pZ[k] -= zEnd * t / moving;
      if (CLOSE_HORIZONTAL) pH[k] -= hEnd * t / moving;
    }

    // ---- The bottom of the rep ----
    int bottom = 0;
    for (int k = 1; k < n; k++) if (pZ[k] < pZ[bottom]) bottom = k;
    r.rom = -pZ[bottom];
    r.hBottom = pH[bottom];

    // ---- Timings and speeds ----
    r.eccTime = r.concTime = r.pauseTime = 0;
    r.pcv = 0;
    float concDist = 0, hMin = 0, hMax = 0;
    for (int k = 0; k < n; k++) {
      if (pH[k] < hMin) hMin = pH[k];
      if (pH[k] > hMax) hMax = pH[k];
      if (s[k].gap) { r.pauseTime += s[k].dt; continue; }
      if (k < bottom && vZ[k] < -V_MOVING) r.eccTime += s[k].dt;
      if (k > bottom && vZ[k] > V_MOVING) {
        r.concTime += s[k].dt;
        concDist += pZ[k] - pZ[k - 1];
        if (vZ[k] > r.pcv) r.pcv = vZ[k];
      }
    }
    r.mcv = r.concTime > 0 ? concDist / r.concTime : 0;
    r.hRange = hMax - hMin;

    // ---- A thinned-out copy of the path, for the screen and the laptop ----
    r.nPts = 0;
    r.bottomPt = 0;
    r.t[0] = 0; r.h[0] = 0; r.z[0] = 0;  // starts at lockout
    r.nPts = 1;
    t = 0;
    for (int k = 0; k < n; k++) {
      t += s[k].dt;
      if (k % PATH_EVERY == 0 || k == bottom || k == n - 1) {
        if (k == bottom) r.bottomPt = r.nPts;
        r.t[r.nPts] = t;
        r.h[r.nPts] = pH[k];
        r.z[r.nPts] = pZ[k];
        r.nPts++;
      }
    }

    return r.rom < MAX_ROM && r.pcv < MAX_PCV && r.eccTime > 0.1f && r.concTime > 0.1f;
  }
};
