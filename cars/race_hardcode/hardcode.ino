/* 30.530 2D - line following with corner detection, helped by a measured route table, for both cars. Set CAR (1 or 2) before uploading.
 *
 * The route is a table. Segment k = drive straight about L[k] mm, then event k (a turn).
 *   Straight  speed from the shared time table (both cars aim at the same corner times, so they stay level),
 *             heading from the gyro, LQR (PD on the observer estimates) keeps the car on the tape:
 *             centred, or riding the turn-side edge (RIDE mm towards the turn side).
 *   Event     BLUE  blue square on the corner: a light reading between two black ones
 *             EDGE  no square: riding the turn-side edge, the outer sensor on that side turns black
 *             RED   car 2 bridges: riding right, a sensor reads red -> turn a1, cross the diagonal
 *                   until the tape (or 1.3 x its length), turn the rest
 *             NONE  turn at L
 *             END   last segment: drive to the wall, the first bump stops the car
 *   Detection only counts inside a window before L. Seen -> drive PRE mm more, then turn.
 *   Not seen by L + MISS -> turn there anyway (logged as a miss).
 * Survey lap = TSCL 0 and VMAX 250 (no time table, slow); A on the STOP screen prints the measured lengths.
 * Sign convention: + = left (counter-clockwise). DN1 = left sensor.
 */
#ifndef CAR
#define CAR 1                         // upload: set 1 or 2 here
#endif

#include <Pololu3piPlus32U4.h>
#include <Pololu3piPlus32U4IMU.h>
#include <Wire.h>
#include <EEPROM.h>
#include "line_holder.h"
using namespace Pololu3piPlus32U4;

OLED display;
Buzzer buzzer;
LineHolder lineHolder;                // = LineSensors without the destructor (see line_holder.h)
LineSensors &lineSensors = lineHolder.s;
BumpSensors bumpSensors;
Motors motors;
Encoders encoders;
IMU imu;
ButtonA buttonA;
ButtonB buttonB;
ButtonC buttonC;

// ---------------- geometry and fixed parameters ----------------
const float SENSOR_Y[5] = { 30, 10, 0, -10, -30 };   // mm sideways, DN1..DN5
const float XS = 38;                  // mm, sensor bar ahead of the wheel axle
const float HALF_TAPE = 35;           // tape is 70 mm wide
const float TRACK_MM = 89.2;
const float MMS_PER_UNIT = 3.75;      // motor command -> mm/s
const float MM_PER_COUNT = 0.3030;
const float GYRO_SCALE = 1.070;
const float DEG2RAD = 0.0174533;
const int16_t MAX_UNITS = 400;
const float W_MAX = 6.0;              // rad/s, straight-line steering limit
const uint32_t BUMP_IGNORE_MS = 1000;
const uint16_t TURN_TIMEOUT_MS = 1500;
const int16_t V_BUMP = 250;           // mm/s into the wall
const float MISS_MM = 0;              // corner not seen: turn this far after L (12-04: 0, L is the measured turn point; 20 piled up over D-E-F)
const float BLIND_MM = 150;           // start box: no line readings for this far (gyro only)
const float END_BLIND_MM = 230;       // last segment: no line readings for the last this many mm before L (the yellow box, ~225 mm)
const float RED_END_MM = 40;          // diagonal: drive this far after reaching the tape, then turn
const float TURN_EST_MS = 250;        // a plain turn takes about this long (12-04 logs: 210-300 ms)
const uint8_t DET_N = 2;              // detection: this many hits in a row
const uint16_t BLUE_LVL = 500;        // between two black sensors, below this = blue
const uint8_t BUMP_PCT = 55;          // bump threshold = baseline x (100 + BUMP_PCT)%: start (WAIT)
const uint8_t BUMP_PCT_WALL = 35;     // last WALL_WIN_MM before L: lower, so the wall stops the car (12-04: car 2 pushed ~2 s at 55)
const float WALL_WIN_MM = 150;

enum Det : uint8_t { NONE, BLUE, EDGE, RED, END };

// ---------------- the route (mm from the diagram, 1.45 mm/px; replace with survey numbers) ----------------
// Segment k ends with event k. Corners in the diagram:
//   car 1: A 1 2 3 4 5 B (right) | C D E F (left) | wall      car 2: 4 5 B red1 ring ring red2 (right) | 7 8 G 9 (left) | wall
// Both cars turn right 7 times, then left 4 times: event k of car 1 is paired with event k of car 2.
const uint8_t NSEG = 12;
const int8_t TURN[NSEG] = { -90, -90, -90, -90, -90, -90, -90, 90, 90, 90, 90, 0 };
// Time table, the same for both cars (ms from the start, x TSCL%): T_MS = start event k (reach the corner),
// GO_MS = leave for segment k (a car that finished its turn early waits, so both cars set off level).
// Written by plan_times.py --write; rerun after the survey.
const uint16_t T_MS[NSEG] = { 1200, 3830, 6530, 9050, 12580, 15760, 18770, 22200, 24820, 27500, 29550, 31130 };
const uint16_t GO_MS[NSEG] = { 0, 1620, 4250, 6960, 10280, 13000, 16180, 19870, 22620, 25250, 27920, 29970 };
#if CAR == 1
const int16_t L_MM[NSEG] = { 113, 539, 558, 716, 724, 845, 885, 901, 828, 856, 511, 487 };
const uint8_t DET[NSEG] = { NONE, BLUE, BLUE, BLUE, BLUE, BLUE, EDGE, EDGE, EDGE, EDGE, EDGE, END };
const int8_t RED_A1[2] = { 0, 0 };            // no red for car 1
const int16_t RED_DIAG[2] = { 0, 0 };
const int8_t TRIM[NSEG] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 12, 0 };    // 12-04 14:10: last corner (F, left) turned short, ran past the wall
#else
const int16_t L_MM[NSEG] = { 294, 841, 874, 824, 885, 1139, 1096, 693, 506, 532, 124, 361 };
const uint8_t DET[NSEG] = { BLUE, BLUE, EDGE, RED, EDGE, EDGE, RED, BLUE, BLUE, EDGE, BLUE, END };
const int8_t RED_A1[2] = { -45, -67 };        // first turn onto each bridge, deg (the rest of -90 after it). 12-04: bridge 1 is about 45 deg on the track
const int16_t RED_DIAG[2] = { 204, 169 };     // diagonal length, mm (bridge 1: same 144 mm forward as at 29 deg)
const int8_t TRIM[NSEG] = { 0, 0, -15, 0, -20, -15, 0, 0, 0, 0, 0, 0 };   // 12-04: B and the two outer-ring corners turned short (13:50: ringBL -20)
#endif

// 12-03: chorus melody (see ../tune_test). Loops seamlessly.
const char tune[] PROGMEM =
  "!T114 L16 O4"
  " cdfd a8ra8.g4. cdfd g8rg8.f8.ed8 cdfd f4g8e8.dc8.rc8 g4f2"
  " cdfd a8ra8.g4. cdfd >c4e8f8.ed8 cdfd f4g8e8.dc8.rc8 g4f2";

// ---------------- parameters (WAIT menu, EEPROM from 512: the race programs keep 0..133) ----------------
struct Params
{
  uint16_t magic;
  uint8_t start, tScale;              // first segment; % of T_MS (0 = no time table: VMAX all the way)
  int16_t vMax, acc, vApp;           // mm/s, mm/s^2
  uint8_t preB, preE, preR, ride, win; // mm
  int16_t turnW;                      // deg/s
  uint8_t tLead;                      // turn ends this many deg early
  uint8_t wn10;                       // LQR wn x 10: k1 = wn^2 / v, k2 = 1.414 wn
  uint8_t redLvl;                     // below this (and not black) = red; red reads 0-30, floor 110-170
};
const Params DEFAULTS = { 0x4F30 + CAR, 0, 100, 600, 1500, 300,
                          55, 64, 10, 15, 120, 400, 6, 70, 70 };   // PRE R 30 -> 10 (12-04: bridge 1 turned late)
const int EEPROM_ADDR = 512;
Params P;

// ---------------- state ----------------
enum State { WAIT, RUN, STOP } state = WAIT;
enum Meas : uint8_t { M_NONE, M_EDGE, M_ALL };
struct Rec { int16_t sDet, sTurn; uint16_t tMs, tGo; uint8_t how; int8_t hErr; uint8_t noneCm; };
// tGo: left for this segment; how: 0 not reached, 1 seen, 2 missed;
// hErr: heading vs the segment at the turn start, deg; noneCm: longest stretch without tape, cm
Rec rec[NSEG];
int16_t diag[2];                      // diagonal: where the tape was found, -1 = not found
bool aborted = false, ledOn = false;
uint16_t v[5];
float odoMm = 0, angleDeg = 0, rateDps = 0;
int16_t gyroOffset = 0;
uint16_t gyroLastUs = 0;
uint32_t ledMs = 0, screenMs = 0, runMs = 0;
uint8_t item = 0, misses = 0;

void service()                        // every loop: heading, distance, LEDs, music, B = abort
{
  imu.readGyro();
  uint16_t now = micros();
  uint16_t dt = now - gyroLastUs;
  gyroLastUs = now;
  rateDps = (imu.g.z - gyroOffset) * 0.07f * GYRO_SCALE;
  angleDeg += rateDps * dt * 1e-6f;
  odoMm += (encoders.getCountsAndResetLeft() + encoders.getCountsAndResetRight()) * 0.5f * MM_PER_COUNT;
  if (state == RUN)
  {
    if (!buzzer.isPlaying()) buzzer.playFromProgramSpace(tune);
    if (millis() - ledMs > 250) { ledMs = millis(); ledOn = !ledOn; ledRed(ledOn); ledGreen(!ledOn); }
    if (buttonB.getSingleDebouncedPress()) aborted = true;
  }
}

void gyroZero(uint16_t ms)
{
  int32_t total = 0;
  uint16_t n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < ms) { if (imu.gyroDataReady()) { imu.readGyro(); total += imu.g.z; n++; } }
  if (n > 50) gyroOffset = total / n;
  gyroLastUs = micros();
}

// ---------------- sensors ----------------

// Own copy of the library calibration (same rule and scaling). The library's version allocates its
// arrays with realloc, which pulls about 1 KB of malloc code into flash.
uint16_t calMin[5] = { 4000, 4000, 4000, 4000, 4000 }, calMax[5];
void calibrateLine()                  // 10 reads; an extreme only counts if all 10 reads pass it
{
  uint16_t lo[5], hi[5];
  for (uint8_t j = 0; j < 10; j++)
  {
    lineSensors.read(v);
    for (uint8_t i = 0; i < 5; i++)
    {
      if (j == 0 || v[i] > hi[i]) hi[i] = v[i];
      if (j == 0 || v[i] < lo[i]) lo[i] = v[i];
    }
  }
  for (uint8_t i = 0; i < 5; i++)
  {
    if (lo[i] > calMax[i]) calMax[i] = lo[i];
    if (hi[i] < calMin[i]) calMin[i] = hi[i];
  }
}

void readLine()                       // v = calibrated 0 (white) .. 1000 (black)
{
  lineSensors.read(v);
  for (uint8_t i = 0; i < 5; i++)
  {
    uint16_t d = calMax[i] - calMin[i];
    int32_t x = d ? ((int32_t)v[i] - calMin[i]) * 1000 / d : 0;
    v[i] = constrain(x, 0, 1000);
  }
}

float cross(uint8_t a, uint8_t b, const uint16_t *s)   // a black, b white: where the reading passes 500
{
  return SENSOR_Y[a] + (SENSOR_Y[b] - SENSOR_Y[a]) * (s[a] - 500.0f) / (float)(s[a] - s[b]);
}

// Tape centre c (mm left of the bar centre) from the longest black run. All black = centred within 5 mm.
Meas measure(float &c)
{
  uint16_t s[5];
  for (uint8_t k = 0; k < 5; k++) s[k] = v[k];
  for (uint8_t k = 1; k < 4; k++) if (s[k] < 500 && s[k - 1] >= 500 && s[k + 1] >= 500) s[k] = 1000;  // blue hole
  int8_t bi = -1, bj = -1;
  for (int8_t i = 0; i < 5; )
  {
    if (s[i] < 500) { i++; continue; }
    int8_t j = i;
    while (j < 4 && s[j + 1] >= 500) j++;
    if (bi < 0 || j - i > bj - bi) { bi = i; bj = j; }
    i = j + 1;
  }
  if (bi < 0) return M_NONE;
  if (bi == 0 && bj == 4) { c = 0; return M_ALL; }
  if (bi == 0) c = cross(bj, bj + 1, s) + HALF_TAPE;          // only the right edge is under the bar
  else if (bj == 4) c = cross(bi, bi - 1, s) - HALF_TAPE;     // only the left edge
  else c = 0.5f * (cross(bi, bi - 1, s) + cross(bj, bj + 1, s));
  return M_EDGE;
}

bool hole()                           // blue square: a light reading with black on both sides
{
  for (uint8_t k = 1; k < 4; k++)
  {
    if (v[k] >= BLUE_LVL) continue;
    bool l = false, r = false;
    for (uint8_t i = 0; i < k; i++) if (v[i] >= 500) l = true;
    for (uint8_t i = k + 1; i < 5; i++) if (v[i] >= 500) r = true;
    if (l && r) return true;
  }
  return false;
}

bool anyRed() { for (uint8_t k = 0; k < 5; k++) if (v[k] < P.redLvl) return true; return false; }

// cruise speed that covers d mm in tr s, starting at v0 and ending at vE (acc / decel losses included)
float plan(float d, float tr, float v0, float vE)
{
  if (tr < 0.05f || d <= 0) return P.vMax;
  float u = d / tr;
  for (uint8_t i = 0; i < 3; i++)
  {
    float loss = (u - vE) * (u - vE);
    if (u > v0) loss += (u - v0) * (u - v0);
    u = constrain((d + loss / (2.0f * P.acc)) / tr, 0.0f, 2.0f * P.vMax);
  }
  return constrain(u, 80.0f, (float)P.vMax);
}


// ---------------- screens and menu ----------------
void applyBumpPct(uint8_t pct)
{
  for (uint8_t k = 0; k < 2; k++)
  {
    uint32_t th = bumpSensors.baseline[k] + (uint32_t)bumpSensors.baseline[k] * pct / 100;
    bumpSensors.threshold[k] = (th > bumpSensors.timeout) ? bumpSensors.timeout : th;
  }
}


void print3(uint16_t x)
{
  if (x > 999) x = 999;
  if (x < 100) display.print(' ');
  if (x < 10)  display.print(' ');
  display.print(x);
}

void out(int32_t x, char c) { Serial.print(x); Serial.write(c); }

// USB: "car,tscl,ms,misses", then per event "k,det,how,sDet,sTurn,tMs,T,tGo,hErr,noneCm", the diagonals,
// the lengths as a table line, and "P,start,tscl,vmax,acc,vapp,preB,preE,preR,ride,win,turnW,tLead,wn10,red<,mV"
void dump()
{
  out(CAR, ','); out(P.tScale, ','); out(runMs, ','); out(misses, '\n');
  for (uint8_t k = 0; k < NSEG; k++)
  {
    out(k, ','); out(DET[k], ','); out(rec[k].how, ','); out(rec[k].sDet, ',');
    out(rec[k].sTurn, ','); out(rec[k].tMs, ','); out(T_MS[k], ','); out(rec[k].tGo, ',');
    out(rec[k].hErr, ','); out(rec[k].noneCm, '\n');
  }
  Serial.print(F("diag,")); out(diag[0], ','); out(diag[1], '\n');
  Serial.print(F("L_MM = {"));
  for (uint8_t k = 0; k < NSEG; k++) out(rec[k].sTurn, k < NSEG - 1 ? ',' : '}');
  Serial.write('\n');
  Serial.print(F("P,")); out(P.start, ','); out(P.tScale, ','); out(P.vMax, ','); out(P.acc, ',');   // menu values (12-04)
  out(P.vApp, ','); out(P.preB, ','); out(P.preE, ','); out(P.preR, ','); out(P.ride, ',');
  out(P.win, ','); out(P.turnW, ','); out(P.tLead, ','); out(P.wn10, ','); out(P.redLvl, ',');
  out(readBatteryMillivolts(), '\n');
  display.gotoXY(0, 3); display.print(F("log sent"));
}

void stopRace(const __FlashStringHelper *why, uint8_t k)
{
  motors.setSpeeds(0, 0);
  buzzer.stopPlaying();
  ledRed(0); ledGreen(0);
  state = STOP;
  applyBumpPct(BUMP_PCT);
  runMs = millis() - runMs;
  bool done = (k == NSEG - 1 && rec[k].how == 1);
  if (done) buzzer.play("L16 O5 g e c");
  display.clear();
  display.print(why); display.print(' '); display.print(k);
  display.gotoXY(0, 1); display.print(runMs); display.print(F("ms m")); display.print(misses);
  display.gotoXY(0, 2); display.print(F("A=log car")); display.print(CAR);   // 11 columns
  display.gotoXY(0, 3); display.print(F("B=new"));
}

void item8(const __FlashStringHelper *n, uint8_t &x, int8_t step, uint8_t lo, uint8_t hi, int8_t dir)
{
  x = constrain((int16_t)x + step * dir, lo, hi);
  display.print(n); display.print(x);
}

void item16(const __FlashStringHelper *n, int16_t &x, int16_t step, int16_t lo, int16_t hi, int8_t dir)
{
  x = constrain(x + step * dir, lo, hi);
  display.print(n); display.print(x);
}

// WAIT menu line 1: B = next item, A = minus, C = plus (dir 0 = only show). Saved to EEPROM at once.
const uint8_t N_ITEMS = 14;
void menu(int8_t dir)
{
  display.gotoXY(0, 1);
  switch (item)
  {
    case 0:  item8(F("TSCL% "), P.tScale, 2, 0, 250, dir); break;
    case 1:  item16(F("VMAX "), P.vMax, 20, 100, 1400, dir); break;
    case 2:  item16(F("VAPP "), P.vApp, 10, 60, 1000, dir); break;
    case 3:  item8(F("WIN "), P.win, 10, 20, 250, dir); break;
    case 4:  item16(F("ACC "), P.acc, 100, 300, 5000, dir); break;
    case 5:  item16(F("TURNW "), P.turnW, 20, 100, 1000, dir); break;
    case 6:  item8(F("TLEAD "), P.tLead, 1, 0, 45, dir); break;
    case 7:  item8(F("PRE B "), P.preB, 2, 0, 200, dir); break;
    case 8:  item8(F("PRE E "), P.preE, 2, 0, 200, dir); break;
    case 9:  item8(F("PRE R "), P.preR, 2, 0, 200, dir); break;
    case 10: item8(F("RIDE "), P.ride, 1, 0, 30, dir); break;
    case 11: item8(F("WNx10 "), P.wn10, 5, 10, 200, dir); break;
    case 12: item8(F("RED< "), P.redLvl, 5, 0, 250, dir); break;
    case 13: item8(F("START "), P.start, 1, 0, NSEG - 1, dir); break;
  }
  display.print(F("    "));
  if (dir) { applyBumpPct(BUMP_PCT); EEPROM.put(EEPROM_ADDR, P); buzzer.play("L32 O6 c"); }
}

void enterWait()
{
  motors.setSpeeds(0, 0);
  state = WAIT;
  display.clear();
  display.print(F("car")); display.print(CAR); display.print(F(" A- C+"));
  menu(0);
}

// WAIT lines 2-3: DN1..DN5, the tape centre (W none, B all black), b = blue hole, r = red
void showSensors()
{
  if (millis() - screenMs < 100) return;
  screenMs = millis();
  readLine();
  float c = 0;
  Meas m = measure(c);
  display.gotoXY(0, 2);
  print3(v[0]); display.print(' '); print3(v[1]); display.print(' '); print3(v[2]);
  display.gotoXY(0, 3);
  print3(v[3]); display.print(' '); print3(v[4]); display.print(' ');
  if (m == M_EDGE) { int16_t e = (int16_t)c; if (e >= 0) display.print('+'); display.print(e); }
  else display.print(m == M_ALL ? 'B' : 'W');
  display.print(hole() ? 'b' : ' ');
  display.print(anyRed() ? 'r' : ' ');
  display.print(F("  "));
}

// ---------------- the run ----------------
void runRace()
{
  aborted = false;
  state = RUN;
  for (uint8_t i = 0; i < NSEG; i++) rec[i] = { -1, -1, 0, 0, 0, 0, 0 };
  diag[0] = diag[1] = -1;
  misses = 0;
  uint8_t k = P.start, red = 0;
  for (uint8_t i = 0; i < k; i++) if (DET[i] == RED) red++;
  bool sync = P.tScale > 0 && k == 0;
  display.clear(); display.print(F("RACE car")); display.print(CAR);

  float H = 0;                        // heading of the current segment, deg
  float turnTo = 0;                   // heading the turn is going to
  float segStart = 0, vCmd = 0, yHat = 0, bHat = 0, sDet = -1, sBlack = -1;
  uint8_t phase = 0;                  // 0 straight, 1 turn, 2 red diagonal, 3 red second turn
  uint8_t nHit = 0;
  bool seenW = false;                 // EDGE: the outer sensor was white inside the window
  bool wallWin = false;               // the low bump threshold is on
  int8_t lastSide = 0;                // where the tape was last seen (+ = left)
  float noneMm = 0;                   // distance without any tape under the bar
  float hF = 0;                       // averaged heading while on the tape, deg
  odoMm = 0; angleDeg = 0; gyroLastUs = micros();
  uint32_t lastUs = micros(), phaseMs = millis();
  runMs = millis();

  while (!aborted)
  {
    service();
    uint32_t nowUs = micros();
    float dt = min((nowUs - lastUs) * 1e-6f, 0.05f);
    lastUs = nowUs;
    uint16_t t = millis() - runMs;
    float s = odoMm - segStart;
    uint8_t det = DET[k];
    int8_t side = (TURN[k] < 0) ? -1 : 1;
    float L = L_MM[k];
    float wCmd = 0, vTarget = 0;

    readLine();

    if (det == END)                   // the wall: first bump stops the car
    {
      if (!wallWin && s > L - WALL_WIN_MM) { applyBumpPct(BUMP_PCT_WALL); wallWin = true; }
      bumpSensors.read();
      if (t > BUMP_IGNORE_MS && (bumpSensors.leftIsPressed() || bumpSensors.rightIsPressed()))
      { rec[k].how = 1; rec[k].sTurn = s; rec[k].tMs = t; stopRace(F("DONE"), k); return; }
      if (s > L + 300) { stopRace(F("NOWALL"), k); return; }
    }

    if (phase == 0)
    {
      // ---- straight: LQR on the tape ----
      float pre = (det == BLUE) ? P.preB : (det == EDGE) ? P.preE : (det == RED) ? P.preR : 0;
      float Ld = L - pre;
      bool inWin = det != NONE && det != END && s >= max(Ld - P.win, 30.0f);
      bool ride = (det == EDGE || det == RED);
      float yT = ride ? side * P.ride : 0;           // where the car should sit, mm left of the tape centre
      float vm = max(vCmd, 150.0f);
      float th = (angleDeg - H) * DEG2RAD - bHat;    // heading vs the tape
      yHat += vCmd * th * dt;                        // observer: predict (real speed: no drift while waiting)
      bool blind = (det == END && s > L - END_BLIND_MM) || (k == 0 && s < BLIND_MM);   // blue start box / yellow end box: hold the gyro heading
      float c = 0;
      Meas m = blind ? M_NONE : measure(c);
      float yb = yHat + XS * th, r = 0;              // bar offset = y + XS * th
      if (m == M_EDGE) { r = -c - yb; lastSide = (c > 0) ? 1 : -1; }
      else if (m == M_ALL && (!ride || !inWin))      // all black: the bar is within 5 mm of the centre
        r = constrain(yb, -5.0f, 5.0f) - yb;
      yHat += 15.0f * r * dt;                        // correct
      bHat -= (25.0f / vm) * r * dt;                 // tape direction vs the gyro heading
      noneMm = (m == M_NONE && !blind) ? noneMm + vCmd * dt : 0;
      if (s > 150 && m != M_NONE && fabs(rateDps) < 30 && fabs(yHat - yT) < 15)   // on the tape, not swerving: average heading = tape direction
        hF += (angleDeg - hF) * min(vCmd * dt / 150.0f, 1.0f);
      yHat = constrain(yHat, -40.0f, 40.0f);
      bHat = constrain(bHat, -0.3f, 0.3f);
      float wn = P.wn10 * 0.1f;
      wCmd = constrain(-(wn * wn / vm) * (yHat - yT) - 1.414f * wn * th, -W_MAX, W_MAX);
      if (noneMm > rec[k].noneCm * 10.0f) rec[k].noneCm = min(noneMm * 0.1f, 255.0f);
      bool lost = noneMm > 40 && det != END && s < L - 80;   // no tape for 40 mm: turn back to where it was. Not in the last 80 mm:
                                                     // there the bar (38 mm ahead) is past the end of the tape (35 mm after the corner)
      if (lost) wCmd = lastSide * 3.0f;
      wCmd *= min(vCmd * 0.01f, 1.0f);              // slow or waiting for the time table: steer less, no spinning on the spot

      // ---- corner detection inside the window ----
      if (inWin && sDet < 0)
      {
        uint16_t vo = v[side < 0 ? 4 : 0];
        if (vo < 300) seenW = true;                   // hysteresis: the tape edge under the sensor reads ~500
        bool hit = (det == BLUE) ? hole()
                 : (det == EDGE) ? (seenW && vo >= 800 && fabs(yHat - yT) < 10)   // white, then black
                 : anyRed();
        nHit = hit ? nHit + 1 : 0;
        if (nHit >= ((det == RED) ? DET_N + 2 : DET_N)) { sDet = s; rec[k].sDet = s; rec[k].how = 1; }   // red: floor noise can dip under RED<
      }
#ifdef SIM_LOG
      SIM_LOG(k, s, yHat, yT, th, bHat, c, m, H, hF);   // simulator only, nothing on the car
#endif

      // ---- speed: time table, braking curve, acceleration limit ----
      float sLate = L + ((det == NONE || det == END) ? 0 : MISS_MM);   // L = measured turn point: never turn later than this
      float sTurn = (sDet >= 0) ? min(sDet + pre, sLate) : sLate;
      float dRem = sTurn - s;
      float vEnd = (det == END) ? V_BUMP : 0;
      float vLim = sqrt(vEnd * vEnd + 2.0f * P.acc * max(dRem, 0.0f));
      if (sDet < 0 && det != NONE && det != END)    // cross the window at VAPP
        vLim = min(vLim, (float)sqrt((float)P.vApp * P.vApp + 2.0f * P.acc * max(Ld - P.win - s, 0.0f)));
      float vS = P.vMax;
      float tArr = T_MS[k] * (P.tScale / 100.0f);
      if (det != RED && det != END)                 // 12-04: reach the corner later rather than wait at GO for the other car
        tArr = max(tArr, GO_MS[k + 1] * (P.tScale / 100.0f) - TURN_EST_MS);
      if (sync) vS = plan(L - s, (tArr - t) * 0.001f, vCmd, vEnd);
      vTarget = max(min(vS, vLim), 60.0f);
      if (lost) vTarget = min(vTarget, (float)P.vApp);
      if (sync && t < GO_MS[k] * (P.tScale / 100.0f)) vTarget = 0;   // wait for the other car's turn

      if (det != END && dRem <= 0)                  // start the turn
      {
        rec[k].sTurn = s; rec[k].tMs = t; rec[k].hErr = constrain(angleDeg - H, -127.0f, 127.0f);
        if (rec[k].how == 0 && det != NONE) { rec[k].how = 2; misses++; }
        if (s > 300) H += constrain(hF - H, -25.0f, 25.0f);   // re-anchor on the tape: gyro scale (battery), tape not at 90 deg
        turnTo = H + ((det == RED) ? RED_A1[red] : TURN[k] + TRIM[k]);   // TRIM: extra turn, deg (+ = left)
        phase = 1; phaseMs = millis();
      }
    }
    else if (phase == 1 || phase == 3)
    {
      // ---- turn on the gyro ----
      float err = turnTo - angleDeg;
      float wd = min((float)P.turnW, 60.0f + 6.0f * fabs(err));
      wCmd = ((err > 0) ? wd : -wd) * DEG2RAD;
      vCmd = vTarget = 0;
      if (fabs(err) < P.tLead || millis() - phaseMs > TURN_TIMEOUT_MS)
      {
        if (det == RED && phase == 1)               // onto the bridge: cross the diagonal
        { phase = 2; segStart = odoMm; sBlack = -1; seenW = false; vCmd = 0; }
        else                                        // next segment
        {
          if (det == RED) red++;
          H += TURN[k] + TRIM[k];                   // 13:50: the straight keeps the trimmed heading too (turn-only trim swung back outward)
          k++;
          rec[k].tGo = t;
          phase = 0; segStart = odoMm; sDet = -1; nHit = 0; seenW = false; yHat = 0; bHat = 0; noneMm = 0; hF = H;
        }
      }
    }
    else
    {
      // ---- red diagonal: hold the heading until the tape, REDEND mm more, then turn the rest ----
      float d = RED_DIAG[red];
      wCmd = constrain(-4.0f * (angleDeg - turnTo) * DEG2RAD, -W_MAX, W_MAX);
      vTarget = P.vApp;
      uint8_t nb = 0;
      for (uint8_t i = 0; i < 5; i++) if (v[i] >= 500) nb++;
      if (nb == 0) seenW = true;                    // off the tape we came from (on red or floor)
      if (sBlack < 0 && seenW && s > 0.3f * d && nb >= 3 && v[2] >= 500) { sBlack = s; diag[red] = s; }   // then black: the exit tape
      if ((sBlack >= 0 && s >= sBlack + RED_END_MM) || s > 1.3f * d)
      { turnTo = H + TURN[k]; phase = 3; phaseMs = millis(); vCmd = 0; }
    }

    if (phase == 0 || phase == 2)
    {
      float dv = vTarget - vCmd;
      vCmd += constrain(dv, -2.0f * P.acc * dt, P.acc * dt);
    }
    float base = vCmd / MMS_PER_UNIT;
    float diff = -wCmd * TRACK_MM / (2 * MMS_PER_UNIT);   // omega = (vR - vL) / track
    motors.setSpeeds(constrain((int16_t)(base + diff), -MAX_UNITS, MAX_UNITS),
                     constrain((int16_t)(base - diff), -MAX_UNITS, MAX_UNITS));
  }
  stopRace(F("ABORT"), k);
}

// ---------------- setup and loop ----------------
void setup()
{
  Serial.begin(115200);
  EEPROM.get(EEPROM_ADDR, P);
  if (P.magic != DEFAULTS.magic) P = DEFAULTS;
  display.setLayout11x4();
  display.clear();
  display.print(F("car")); display.print(CAR);
  display.gotoXY(0, 3); display.print(F("B = calib"));
  while (!buttonB.getSingleDebouncedPress())
  {
    display.gotoXY(0, 1); display.print(F("batt ")); display.print(readBatteryMillivolts()); display.print(F("mV "));
    delay(100);
  }
  delay(1000);
  for (uint8_t i = 0; i < 80; i++)                  // spin over tape and floor
  {
    bool back = i > 20 && i <= 60;
    motors.setSpeeds(back ? -60 : 60, back ? 60 : -60);
    calibrateLine();
  }
  motors.setSpeeds(0, 0);
  Wire.begin();
  imu.init();
  imu.enableDefault();
  imu.configureForTurnSensing();
  display.clear(); display.print(F("gyro: still"));
  delay(500);
  gyroZero(600);
  bumpSensors.calibrate();
  applyBumpPct(BUMP_PCT);
  buzzer.play(">g32>>c32");
  enterWait();
}

void loop()
{
  service();
  if (state == WAIT)
  {
    motors.setSpeeds(0, 0);
    showSensors();
    bumpSensors.read();
    if (bumpSensors.leftIsPressed()) { gyroZero(300); runRace(); }   // left bump = go
    else if (buttonB.getSingleDebouncedPress()) { item = (item + 1) % N_ITEMS; menu(0); }
    else if (buttonA.getSingleDebouncedPress()) menu(-1);
    else if (buttonC.getSingleDebouncedPress()) menu(+1);
  }
  else if (state == STOP)
  {
    motors.setSpeeds(0, 0);
    if (buttonA.getSingleDebouncedPress()) dump();
    if (buttonB.getSingleDebouncedPress()) enterWait();
  }
}
