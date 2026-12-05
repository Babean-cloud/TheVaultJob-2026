// Simulated 3pi+ 32U4 for running hardcode.ino on a PC (see ../sim_run.py).
// Every hardware call advances a virtual clock; the car moves on the map built by ../sim_map.py.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <vector>
#include <random>

// ---------------- Arduino basics ----------------
class __FlashStringHelper;
#define F(s) (reinterpret_cast<const __FlashStringHelper *>(s))
#define PROGMEM
#define min(a, b) ((a) < (b) ? (a) : (b))
#define max(a, b) ((a) > (b) ? (a) : (b))
#define constrain(x, lo, hi) ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))
using std::sqrt;
using std::fabs;

namespace sim
{
// world: image pixels (x right, y down) scaled to mm; heading th in rad, counter-clockwise on the screen
const double MM_PER_PX = 1.45;
int W = 0, H = 0;
std::vector<uint16_t> map;
double x = 0, y = 0, th = 0;          // axle position mm (y up = -image y), heading rad
double vl = 0, vr = 0;                // wheel speeds mm/s
int16_t cmdL = 0, cmdR = 0;
double tUs = 0;                       // virtual time
double encL = 0, encR = 0;            // fractional counts
double gyroRaw = 0;
bool startPress = false, aPress = false, bumped = false;
double limitS = 60;
FILE *trace = nullptr;
double lastTrace = -1;
std::mt19937 rng(1);
std::normal_distribution<double> gauss(0.0, 1.0);
// imperfections (set by sim_run.py)
double spdK = 1.0, spdKR = 1.0;       // real speed / nominal, right wheel extra factor
double encK = 1.0;                    // encoder counts / true
double gyroK = 1.0, gyroBiasDps = 0.3;
double trackMm = 89.2;
double sensorNoise = 15;
double tau = 0.05;                    // wheel speed lag s

const double SX[5] = { 29, 40, 43, 40, 29 };     // mm ahead of the axle
const double SY[5] = { 30, 10, 0, -10, -30 };    // mm left

inline uint16_t at(double X, double Y)             // packed reading + class at a world point
{
  int px = (int)std::lround(X / MM_PER_PX), py = (int)std::lround(-Y / MM_PER_PX);
  if (px < 0 || py < 0 || px >= W || py >= H) return 150;
  return map[(size_t)py * W + px];
}

void step(double dt)
{
  double tl = cmdL * 3.75 * spdK, tr = cmdR * 3.75 * spdK * spdKR;
  double a = 1 - std::exp(-dt / tau);
  vl += (tl - vl) * a;
  vr += (tr - vr) * a;
  if (bumped) { vl = (std::min)(vl, 0.0); vr = (std::min)(vr, 0.0); }   // against the wall
  double v = 0.5 * (vl + vr), w = (vr - vl) / trackMm;
  x += v * std::cos(th) * dt;
  y += v * std::sin(th) * dt;
  th += w * dt;
  encL += vl * dt / 0.3030 * encK;
  encR += vr * dt / 0.3030 * encK;
  gyroRaw = (w * 57.2958 * gyroK + gyroBiasDps) / (0.07 * 1.070) + gauss(rng) * 3;
  // bump: a point 50 mm ahead (or 35 mm ahead, 30 mm to either side) on the green block
  for (int k = -1; k <= 1; k++)
  {
    double fx = (k == 0) ? 50 : 35, fy = 30.0 * k;
    double X = x + fx * std::cos(th) - fy * std::sin(th), Y = y + fx * std::sin(th) + fy * std::cos(th);
    if ((at(X, Y) >> 12) == 5) bumped = true;
  }
}

void advance(double us)
{
  const double STEP = 250;
  while (us > 0)
  {
    double d = (std::min)(us, STEP);
    step(d * 1e-6);
    tUs += d;
    us -= d;
  }
  if (trace && tUs * 1e-6 - lastTrace >= 0.01)
  {
    lastTrace = tUs * 1e-6;
    std::fprintf(trace, "%.3f,%.1f,%.1f,%.2f,%d,%d\n", lastTrace, x / MM_PER_PX, -y / MM_PER_PX, th * 57.2958, cmdL, cmdR);
  }
}
}  // namespace sim

extern bool aborted;
inline uint32_t millis() { sim::advance(2); if (sim::tUs * 1e-6 > sim::limitS) aborted = true; return (uint32_t)(sim::tUs / 1000); }
inline uint32_t micros() { sim::advance(2); return (uint32_t)sim::tUs; }
inline void delay(uint32_t ms) { sim::advance(ms * 1000.0); }

// ---------------- printing (OLED and USB) ----------------
struct Printer
{
  bool out;
  void print(const __FlashStringHelper *s) { if (out) std::fputs((const char *)s, stdout); }
  void print(const char *s) { if (out) std::fputs(s, stdout); }
  void print(char c) { if (out) std::fputc(c, stdout); }
  void print(int v) { if (out) std::printf("%d", v); }
  void print(unsigned v) { if (out) std::printf("%u", v); }
  void print(long v) { if (out) std::printf("%ld", v); }
  void print(unsigned long v) { if (out) std::printf("%lu", v); }
  void print(long long v) { if (out) std::printf("%lld", v); }
  void print(double v) { if (out) std::printf("%.2f", v); }
  template <class T> void println(T v) { print(v); print('\n'); }
  void write(char c) { print(c); }
  void begin(long) {}
};
inline Printer Serial = { true };

namespace Pololu3piPlus32U4
{
struct OLED : Printer
{
  OLED() : Printer{ false } {}
  void setLayout11x4() {}
  void clear() {}
  void gotoXY(int, int) {}
};
struct Buzzer
{
  void play(const char *) {}
  void playFromProgramSpace(const char *) {}
  bool isPlaying() { return true; }
  void stopPlaying() {}
};
struct LineSensors
{
  void calibrate() { sim::advance(10000); }
  void read(uint16_t *v)                          // already 0..1000: sim_host sets the calibration to 0..1000
  {
    sim::advance(1200);
    for (int k = 0; k < 5; k++)
    {
      double X = sim::x + sim::SX[k] * std::cos(sim::th) - sim::SY[k] * std::sin(sim::th);
      double Y = sim::y + sim::SX[k] * std::sin(sim::th) + sim::SY[k] * std::cos(sim::th);
      double r = (sim::at(X, Y) & 0xFFF) + sim::gauss(sim::rng) * sim::sensorNoise;
      v[k] = (uint16_t)constrain(r, 0.0, 1000.0);
    }
  }
};
struct BumpSensors
{
  uint16_t baseline[2] = { 1000, 1000 }, threshold[2] = { 1500, 1500 }, timeout = 4000;
  void calibrate() { sim::advance(100000); }
  void read() { sim::advance(400); }
  bool leftIsPressed() { bool p = sim::startPress; sim::startPress = false; return sim::bumped || p; }   // start: once
  bool rightIsPressed() { return sim::bumped; }
};
struct Motors
{
  void setSpeeds(int16_t l, int16_t r) { sim::advance(50); sim::cmdL = l; sim::cmdR = r; }
};
struct Encoders
{
  int16_t take(double &e) { double i = std::trunc(e); e -= i; return (int16_t)i; }
  int16_t getCountsAndResetLeft() { sim::advance(20); return take(sim::encL); }
  int16_t getCountsAndResetRight() { sim::advance(20); return take(sim::encR); }
};
struct IMU
{
  struct { int16_t x, y, z; } g = { 0, 0, 0 };
  void init() {}
  void enableDefault() {}
  void configureForTurnSensing() {}
  bool gyroDataReady() { sim::advance(600); return true; }
  void readGyro() { sim::advance(400); g.z = (int16_t)std::lround(sim::gyroRaw); }
};
struct ButtonA { bool getSingleDebouncedPress() { bool p = sim::aPress; sim::aPress = false; return p; } };
struct ButtonB { int n = 0; bool getSingleDebouncedPress() { return n++ == 0; } };   // once: leave the battery page
struct ButtonC { bool getSingleDebouncedPress() { return false; } };
inline void ledRed(bool) {}
inline void ledGreen(bool) {}
inline uint16_t readBatteryMillivolts() { return 7800; }
}  // namespace Pololu3piPlus32U4

struct TwoWire { void begin() {} };
inline TwoWire Wire;

struct EEPROMClass
{
  uint8_t mem[1024] = {};
  template <class T> T &get(int a, T &t) { std::memcpy(&t, mem + a, sizeof(T)); return t; }
  template <class T> const T &put(int a, const T &t) { std::memcpy(mem + a, &t, sizeof(T)); return t; }
};
inline EEPROMClass EEPROM;
