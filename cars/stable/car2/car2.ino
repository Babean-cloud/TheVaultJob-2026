/* 30.530 2D - CAR 2: follows the tape's RIGHT edge. Race version (red always in WIN mode).
 *
 * Structure, menu, settings and version history: ../版本记录.txt   (comments do not use any flash)
 * Previous (longer) version: ../备份/car2_11-29_精简前.ino.txt
 *
 * Mirror idea: car 2 = "car 1 on a mirror-image track". Edge / observer / LQR work in a MIRRORED view:
 * sensors read in reverse order (s[0] = DN5 = real right), gyro rate negated going in, turn command negated
 * going out. "+" in ye / yHat / thHat / wCmd therefore means the real RIGHT.
 *
 * Modes during a run:
 *   FOLLOW  edge -> observer -> LQR. All tape = ramped search to the right (inner corner).
 *           Red seen -> red mode (follow only red) until it runs into black.
 *   TURN    tape really ended (floor for GAP mm) = outer corner = pivot LEFT:
 *           blind to 45 deg, seek to 80 deg, drive ahead 25 mm, seek again; give up at 150 deg ("TURN?").
 *   FINISH  after both red segments and 4 more TURNs (the C-maze corners): FOLLOW as usual but no more
 *           TURN (floor / yellow frame in the safehouse cannot start a left pivot), first bump stops.
 */
#include <Pololu3piPlus32U4.h>
#include <Pololu3piPlus32U4IMU.h>
#include <Wire.h>
#include <EEPROM.h>
using namespace Pololu3piPlus32U4;

OLED display;
Buzzer buzzer;
LineSensors lineSensors;
BumpSensors bumpSensors;
Motors motors;
Encoders encoders;
IMU imu;
ButtonA buttonA;
ButtonB buttonB;
ButtonC buttonC;

// =====================================================================
// 1. GEOMETRY AND FIXED PARAMETERS
// =====================================================================
const float SENSOR_Y[5] = { 30, 10, 0, -10, -30 };   // mm sideways, mirrored: s[0] = DN5 (+30 = real right)
const float XS = 38;                 // mm, sensor arc ahead of the wheel axle (average)
const float TRACK_MM = 89.2;         // wheel centre to centre
const float MMS_PER_UNIT = 3.75;     // motor command 400 = 1.5 m/s (spec)
const float MM_PER_COUNT = 0.3030;   // this robot (1 m test drove 1.08 m)
const float GYRO_SCALE = 1.070;      // this robot (4 x 90 test turned ~390)
const float DEG2RAD = 0.0174533;

const int16_t MAX_SPEED = 250, MIN_SPEED = -120;   // the inner wheel may reverse
const float WO = 15.0;               // observer bandwidth rad/s
const float SLOW_AT_MM = 20;         // |yHat| at which the speed is down to SLOW
const float TRUST_LO_MM = -12;       // edge further inside = DN1-DN2 dead zone / arc artifact: not trusted
const float REACQ_MM = 8;            // an edge is believed after 2 readings in a row within this
const float TH_MAX = 1.2;            // heading estimate limit rad (~70 deg)
const float RESET_TH = 0.8;          // edge found again with |th| above this = after a corner: th = 0
const float SEARCH_W = 8.0;          // search / TURN rate rad/s at GAIN 1
const uint16_t SEARCH_RAMP_MS = 150; // all-tape search: 30% -> 100% over this (a short drift stays gentle)
const uint16_t FRAME_LVL = 200;      // no tape but >= 2 sensors >= 200 = a frame over the line
const uint32_t LOST_MS = 2500;       // only floor this long = lost: stop
const uint32_t BUMP_IGNORE_MS = 1000;// bumps ignored for the first second (the start bump)
const uint8_t BUMP_RELEASE_MS = 30;  // a press survives bounces shorter than this

const float TURN_BLIND_DEG = 45;     // TURN: readings ignored up to here
const float TURN_FWD_DEG = 80;       // TURN: no edge by here -> drive ahead ...
const float TURN_FWD_MM = 25;        // ... this far (or TURN_FWD_MS), looking for any trusted edge
const uint16_t TURN_FWD_MS = 800;    // 11-29: at CORNER 15 the car (with the vault) did not move at all -> stuck
const int16_t TURN_FWD_SPEED = 50;   // driving ahead needs a real speed (pivoting works at CORNER)
const float TURN_TOL_MM = 10;        // TURN (turning): ends on an edge within this of TARGET
const float TURN_MAX_DEG = 150;      // TURN: no edge by here -> stop "TURN?"
const float FIN_AFTER_RED_MM = 300;  // TURNs closer than this after the down-bridge are not counted
const uint8_t FINISH_TURNS = 4;      // TURNs after the 2nd red = the C-maze corners; then FINISH

const float RED_ARM_MM = 400;        // red counts once this far from the start (off the blue start frame) ...
                                     // ... until 2 red segments are done (the yellow safehouse is after them)
const uint8_t RED_ENTER_N = 2;       // red under a sensor this many loops in a row -> red mode
const float RED_MIN_MM = 40;         // red mode ends at black only after following a red edge this far
const float RED_SEG_MM = 50;         // followed red this far = a real red segment
const float RED_GIVEUP_DEG = 90;     // red mode, red gone: give up after turning this much
const float RED_REENTER_MM = 150;    // after red mode, ignore red this far (the bar's tail)

const bool PLAY_MUSIC = true;        // race day: true (music is scored)
// 12-03: chorus melody, bars 18-27 of the score (see ../tune_test). Loops seamlessly.
const char tune[] PROGMEM =
  "!T114 L16 O4"
  " cdfd a8ra8.g4. cdfd g8rg8.f8.ed8 cdfd f4g8e8.dc8.rc8 g4f2"
  " cdfd a8ra8.g4. cdfd >c4e8f8.ed8 cdfd f4g8e8.dc8.rc8 g4f2";

// =====================================================================
// 2. PARAMETERS TUNED ON THE ROBOT (WAIT menu, EEPROM address 64)
// Layout kept from earlier versions so the saved values survive; useRed is no longer used.
// =====================================================================
struct Params
{
  uint16_t magic;
  uint8_t useRed;                    // (unused)
  int16_t base, slow, corner;        // speeds: clean edge / off edge, short floor, frame / all tape, TURN
  float wn;                          // controller bandwidth: k1 = wn^2/v, k2 = 1.414*wn
  float gain;                        // search / TURN rate = gain * 8 rad/s
  float gapMm;                       // this much floor = the tape really ended (outer corner -> TURN)
  float target;                      // where the right edge sits, mm (10 = under DN4)
  float floorLvl[5], redLvl[5];      // floor / red readings DN1..DN5 (record after calibrating)
  uint8_t bumpPct;                   // bump threshold = calibrated baseline x (100 + bumpPct)%; bigger = harder press
  uint8_t bumpMs;                    // a bump must last this long (filters the nose dip when braking)
  int16_t base2;                     // straight speed after the switch point (C maze)
};
// 12-03: speeds/gains = the values tuned on the robot that evening (stable; backup in ../car2_stable_1203)
const Params DEFAULTS = { 0xC2A4, 1, 166, 110, 15, 7.5f, 0.7f, 14.0f, 14.0f,
                          { 165, 128, 116, 122, 154 }, { 27, 0, 15, 18, 21 }, 55, 20, 98 };
const int EEPROM_ADDR = 64;
Params P;

// ---- black box: last 120 loop states, one every 20 ms (STOP screen: A = print over USB) ----
const uint8_t LOG_N = 120;
struct LogRec { uint8_t st; int8_t ye, yh, th, w; uint8_t base; int16_t hd; };
LogRec logBuf[LOG_N];
uint8_t logHead = 0, logCount = 0;

// =====================================================================
// 3. STATE
// =====================================================================
enum State { WAIT, RUN, STOP };
enum EdgeRead : uint8_t { EDGE_OK, EDGE_ALL_WHITE, EDGE_ALL_BLACK, EDGE_FRAME };
State state = WAIT;
bool aborted = false;
bool redActive = false;              // red may count as tape now
uint8_t redSegs = 0;                 // red segments done this run (also on the STOP screen)
bool redMode = false;                // following only red
uint16_t v[5];                       // calibrated readings, v[0] = DN1 (left)
uint16_t s[5];                       // mirrored scores, s[0] = DN5
float odoMm = 0, angleDeg = 0, rateDps = 0;   // real heading, left +
int16_t gyroOffset = 0;
uint16_t gyroLastUs = 0;
uint32_t ledMs = 0, screenMs = 0;
bool ledOn = false;

void service()                       // every loop: heading, distance, LEDs, music, B = abort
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
    if (PLAY_MUSIC && !buzzer.isPlaying()) buzzer.playFromProgramSpace(tune);
    if (millis() - ledMs > 250) { ledMs = millis(); ledOn = !ledOn; ledRed(ledOn); ledGreen(!ledOn); }
    if (buttonB.getSingleDebouncedPress()) aborted = true;
  }
}

void gyroZero(uint16_t ms)           // zero offset = average while standing still
{
  int32_t total = 0;
  uint16_t n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < ms) { if (imu.gyroDataReady()) { imu.readGyro(); total += imu.g.z; n++; } }
  if (n > 50) gyroOffset = total / n;
  gyroLastUs = micros();
}

// =====================================================================
// 4. EDGE MEASUREMENT
// =====================================================================
uint16_t redScore(uint8_t k)         // 0 at the floor level, 1000 at the red level; black is never red
{
  if (!redActive || v[k] >= 500) return 0;
  float span = P.redLvl[k] - P.floorLvl[k];
  if (fabs(span) <= 40) return 0;
  float t = ((float)v[k] - P.floorLvl[k]) / span;
  return (uint16_t)(1000 * constrain(t, 0.0f, 1.0f));
}

// Inside-out scan (from DN1 towards DN5): our tape = the run nearest the inner side, its outer end = the
// edge, interpolated at 500; a patch beyond a floor gap is a neighbour lane. In red mode only red counts.
EdgeRead scanEdge(float &ye)
{
  for (uint8_t i = 0; i < 5; i++)
  {
    uint16_t r = redScore(4 - i);
    s[i] = redMode ? r : max(r, v[4 - i]);
  }
  // 11-30: the teacher put ~1 x 1 cm blue stickers in the middle of every corner. Over black a sticker reads
  // like floor under ONE sensor (sensors are 10-20 mm apart), leaving a hole in the tape that looked like an
  // edge. A single low sensor between two black ones is filled in: a real floor gap between lanes is 80 mm,
  // wider than the whole sensor bar, so it can never sit between two black sensors.
  for (uint8_t k = 1; k < 4; k++) if (s[k] < 500 && s[k - 1] >= 500 && s[k + 1] >= 500) s[k] = 1000;
  int8_t i = 4;
  while (i >= 0 && s[i] < 500) i--;
  if (i < 0)
  {
    uint8_t n = 0;
    for (uint8_t k = 0; k < 5; k++) if (v[k] >= FRAME_LVL) n++;
    return (!redMode && n >= 2) ? EDGE_FRAME : EDGE_ALL_WHITE;
  }
  while (i > 0 && s[i - 1] >= 500) i--;
  if (i == 0) return EDGE_ALL_BLACK;
  ye = SENSOR_Y[i - 1] + (SENSOR_Y[i] - SENSOR_Y[i - 1]) * (500.0f - s[i - 1]) / (float)(s[i] - s[i - 1]);
  return EDGE_OK;
}

EdgeRead measureEdge(float &ye) { lineSensors.readCalibrated(v); return scanEdge(ye); }

// =====================================================================
// 5. SCREENS AND MENU
// =====================================================================
// Phase speeds (11-29): the cars drive side by side, but in the M maze car 2's lane is ~41 % longer and in the
// C maze ~34 % shorter (lengths measured on the route drawing). BASE is the straight speed before the switch
// point, BASE2 after it; SLOW scales with it. Switch point = car 1's 7th right turn = car 2's 2nd red segment.
// STOP screen: "t" seconds to the switch point and for the whole run, to tune BASE / BASE2 until both cars match.
uint32_t runStartMs = 0, tPhaseMs = 0;
bool phase2 = false;

#define STOP_INFO F("red ")
#define STOP_COUNT redSegs

void printSec(uint32_t ms)           // seconds with one decimal ("--" if not reached)
{
  if (ms == 0) { display.print(F("--")); return; }
  uint16_t d = ms / 100;
  display.print(d / 10); display.print('.'); display.print(d % 10);
}

void applyBumpPct()                  // library formula (baseline + baseline x %), applied without re-calibrating
{
  for (uint8_t k = 0; k < 2; k++)
  {
    uint32_t th = bumpSensors.baseline[k] + (uint32_t)bumpSensors.baseline[k] * P.bumpPct / 100;
    bumpSensors.threshold[k] = (th > bumpSensors.timeout) ? bumpSensors.timeout : th;
  }
}

void stopRace(const __FlashStringHelper *why, bool bumped)
{
  motors.setSpeeds(0, 0);
  buzzer.stopPlaying();
  ledRed(0); ledGreen(0);
  state = STOP;
  if (bumped) buzzer.play("L16 O5 g e c");
  display.clear();
  display.print(why);
  display.gotoXY(0, 1); display.print('t'); printSec(tPhaseMs); display.print(' '); printSec(millis() - runStartMs); display.print(F("  "));
  display.gotoXY(0, 2); display.print(F("A = log"));
  display.gotoXY(0, 2); display.print(F("A=log B=new"));
  display.gotoXY(0, 3); display.print(STOP_INFO); display.print(STOP_COUNT);
}

void print1(float x)                 // one decimal without the float-printing code
{
  int16_t i = (int16_t)(x * 10 + 0.5f);
  display.print(i / 10); display.print('.'); display.print(i % 10);
}

void print3(uint16_t x)              // a reading in 3 characters
{
  if (x > 999) x = 999;
  if (x < 100) display.print(' ');
  if (x < 10)  display.print(' ');
  display.print(x);
}

// WAIT menu line 1: B = next, A = minus, C = plus. (11-30: C: floor / C: red removed - the saved floor and red
// levels stay in use; to re-record them, take recordLevel from ../同学参考_无差速版/car2)
enum Item : uint8_t { IT_BASE, IT_BASE2, IT_SLOW, IT_CORNER, IT_WN, IT_GAIN, IT_GAP, IT_TARGET, IT_BUMPPCT, IT_BUMPMS,
                      N_ITEMS };
uint8_t item = IT_BASE;

void showItem()
{
  display.gotoXY(0, 1);
  switch (item)
  {
    case IT_BASE:   display.print(F("BASE   ")); display.print(P.base); break;
    case IT_BASE2:  display.print(F("BASE2  ")); display.print(P.base2); break;
    case IT_SLOW:   display.print(F("SLOW   ")); display.print(P.slow); break;
    case IT_CORNER: display.print(F("CORNER ")); display.print(P.corner); break;
    case IT_WN:     display.print(F("WN     ")); print1(P.wn); break;
    case IT_GAIN:   display.print(F("GAIN   ")); print1(P.gain); break;
    case IT_GAP:    display.print(F("GAP mm ")); display.print((int)P.gapMm); break;
    case IT_TARGET: display.print(F("TARGET ")); display.print((int)P.target); break;
    case IT_BUMPPCT: display.print(F("BUMP % ")); display.print(P.bumpPct); break;
    case IT_BUMPMS: display.print(F("BUMP ms ")); display.print(P.bumpMs); break;
  }
  display.print(F("    "));
}

void adjust(int8_t dir)
{
  switch (item)
  {
    case IT_BASE:   P.base   = constrain(P.base + 2 * dir, 20, 300); break;    // 12-03: step 2 (was 10) to fine-tune speed
    case IT_BASE2:  P.base2  = constrain(P.base2 + 2 * dir, 20, 300); break;
    case IT_SLOW:   P.slow   = constrain(P.slow + 2 * dir, 10, 200); break;
    case IT_CORNER: P.corner = constrain(P.corner + 2 * dir, 0, 100); break;   // 12-03: step 2 (was 5)
    case IT_WN:     P.wn     = constrain(P.wn + 0.5f * dir, 1.0f, 20.0f); break;
    case IT_GAIN:   P.gain   = constrain(P.gain + 0.1f * dir, 0.1f, 1.0f); break;
    case IT_GAP:    P.gapMm  = constrain(P.gapMm + 2.0f * dir, 0.0f, 40.0f); break;
    case IT_TARGET: P.target = constrain(P.target + 2.0f * dir, -10.0f, 30.0f); break;
    case IT_BUMPPCT: P.bumpPct = constrain(P.bumpPct + 5 * dir, 10, 200); applyBumpPct(); break;
    case IT_BUMPMS: P.bumpMs = constrain(P.bumpMs + 5 * dir, 0, 100); break;
  }
  EEPROM.put(EEPROM_ADDR, P);
  showItem();
}

void enterWait()
{
  motors.setSpeeds(0, 0);
  state = WAIT;
  redActive = true;                  // WAIT screen: "R" top right when a sensor reads red
  display.clear();
  display.print(F("car2 A- C+"));
  showItem();
}

void showSensors()                   // WAIT lines 2-3: DN1..DN5 and the edge (W floor, B all tape, F frame)
{
  if (millis() - screenMs < 100) return;
  screenMs = millis();
  float ye = 0;
  EdgeRead st = measureEdge(ye);
  display.gotoXY(0, 2);
  print3(v[0]); display.print(' '); print3(v[1]); display.print(' '); print3(v[2]);
  display.gotoXY(0, 3);
  print3(v[3]); display.print(' '); print3(v[4]); display.print(' ');
  if (st == EDGE_OK) { int16_t e = (int16_t)ye; if (e >= 0) display.print('+'); display.print(e); display.print(F("  ")); }
  else display.print(st == EDGE_ALL_BLACK ? F("B  ") : st == EDGE_FRAME ? F("F  ") : F("W  "));
  bool red = false;
  for (uint8_t k = 0; k < 5; k++) if (redScore(k) >= 500) red = true;
  display.gotoXY(10, 0); display.print(red ? 'R' : ' ');
}

// =====================================================================
// 6. THE RUN
// =====================================================================
void runRace()
{
  aborted = false;
  odoMm = 0; angleDeg = 0; gyroLastUs = micros();
  state = RUN;
  buzzer.play("L16 O5 c");
  display.clear(); display.print(F("car 2 RUN"));

  float yHat = 0, thHat = 0;                 // observer (mirrored): sideways offset mm, heading vs tape rad
  float floorMm = 0, lastOdo = 0, base = P.slow;
  uint32_t floorSinceMs = 0, logMs = 0, bumpSinceMs = 0, bumpRelMs = 0, searchSinceMs = 0;
  logHead = 0; logCount = 0;
  bool edgeLost = true;                      // no believed edge yet (re-acquire first)
  uint8_t reacqN = 0;
  float reacqYe = 0;
  uint8_t turnPhase = 0;                     // 0 FOLLOW, 1 TURN turning, 2 TURN driving ahead, 3 TURN turning again
  float turnStartDeg = 0, fwdStartMm = 0;
  uint32_t fwdStartMs = 0;
  uint8_t turnsAfterRed = 0;
  int8_t searchDir = 0;                      // last one-sided search: +1 right, -1 left
  bool finishing = false;
  redMode = false; redActive = false;
  uint8_t redSeenN = 0, shownSegs = 255;
  redSegs = 0;
  bool shownOn = true;
  int8_t redDir = 1;                         // red mode, no red: turn this way (+ = real right)
  float redFollowFrom = -1, redExitMm = -1000, redGoneDeg = 0;
  bool redGone = false;
  bool newLine = false;                      // switched black <-> red: the next re-acquisition sets th = 0
  uint32_t lastUs = micros(), runStart = millis();
  runStartMs = runStart; tPhaseMs = 0; phase2 = false;

  while (!aborted)
  {
    service();
    uint32_t now = micros();
    float dt = min((now - lastUs) * 1e-6f, 0.05f);
    lastUs = now;
    float vmm = max(base * MMS_PER_UNIT, 100.0f);    // speed for the gains
    float w = -rateDps * DEG2RAD;                    // MIRROR in
    float dOdo = max(odoMm - lastOdo, 0.0f);
    lastOdo = odoMm;

    redActive = odoMm > RED_ARM_MM && redSegs < 2;
    if (redActive != shownOn || redSegs != shownSegs)   // RUN screen line 2: red ON/off + segments done
    {
      shownOn = redActive; shownSegs = redSegs;
      display.gotoXY(0, 2); display.print(redActive ? F("red ON  ") : F("red off ")); display.print(redSegs);
    }

    // bump: held P.bumpMs (short bounces do not reset it); in FINISH the first touch stops
    bumpSensors.read();
    if (millis() - runStart > BUMP_IGNORE_MS && (bumpSensors.leftIsPressed() || bumpSensors.rightIsPressed()))
    { if (bumpSinceMs == 0) bumpSinceMs = millis(); bumpRelMs = 0; }
    else if (bumpSinceMs != 0)
    { if (bumpRelMs == 0) bumpRelMs = millis(); else if (millis() - bumpRelMs > BUMP_RELEASE_MS) bumpSinceMs = 0; }
    if (bumpSinceMs != 0 && (finishing || millis() - bumpSinceMs >= P.bumpMs))
    { stopRace(finishing ? F("DONE") : F("BUMP"), true); return; }

    // observer: predict
    yHat  += vmm * thHat * dt;
    thHat += w * dt;

    float ye = 0;
    EdgeRead st = measureEdge(ye);
    bool trusted = (st == EDGE_OK) && (redMode || ye >= TRUST_LO_MM);
    float wCmd = 0;
    uint8_t logSt = st + (redMode ? 4 : 0);

    if (turnPhase == 0)
    {
      // ---- red mode: red seen -> follow only red; leave where it runs into black ----
      uint8_t nRed = 0, nBlack = 0;
      int8_t redSide = 0;
      for (uint8_t k = 0; k < 5; k++)
      {
        if (redScore(k) >= 500) { nRed++; redSide += (k > 2) ? 1 : (k < 2 ? -1 : 0); }
        if (v[k] >= 500) nBlack++;
      }
      if (!redMode)
      {
        redSeenN = (nRed > 0 && odoMm - redExitMm > RED_REENTER_MM) ? redSeenN + 1 : 0;
        if (redSeenN >= RED_ENTER_N)
        {
          redMode = true; redGone = false; redFollowFrom = -1;
          redDir = (redSide >= 0) ? 1 : -1;
          edgeLost = true; reacqN = 0; newLine = true;   // a new line: re-acquire, heading from 0
          searchSinceMs = millis() - SEARCH_RAMP_MS;  // red is a decision: full turn rate at once
        }
      }
      else
      {
        if (nRed > 0) redGone = false;
        else if (!redGone) { redGone = true; redGoneDeg = angleDeg; }
        if (redSide != 0) redDir = (redSide > 0) ? 1 : -1;
        if (trusted && !edgeLost && redFollowFrom < 0) redFollowFrom = odoMm;
        bool followed = redFollowFrom >= 0 && odoMm - redFollowFrom > RED_MIN_MM;
        if (!redActive || (redGone && nBlack >= 2 && followed) || (redGone && fabs(angleDeg - redGoneDeg) > RED_GIVEUP_DEG))
        {
          if (redFollowFrom >= 0 && odoMm - redFollowFrom >= RED_SEG_MM) redSegs++;
          if (redSegs >= 2 && !phase2) { phase2 = true; tPhaseMs = millis() - runStartMs; }   // down-bridge done
          redMode = false; redSeenN = 0; redExitMm = odoMm;
          edgeLost = true; reacqN = 0; newLine = true;
        }
      }
      st = scanEdge(ye);                             // re-scan: red mode may have changed
      trusted = (st == EDGE_OK) && (redMode || ye >= TRUST_LO_MM);

      // ---- floor counter (only a trusted edge or all tape resets it) and stops ----
      if (st == EDGE_ALL_WHITE) floorMm += dOdo;
      else if (trusted || st == EDGE_ALL_BLACK) floorMm = 0;
      if (st == EDGE_ALL_WHITE && !redMode) { if (floorSinceMs == 0) floorSinceMs = millis(); } else floorSinceMs = 0;
      if (floorSinceMs != 0 && millis() - floorSinceMs > LOST_MS) { stopRace(F("LOST"), false); return; }

      // ---- outer corner: the tape really ended -> TURN (not in red mode, not in FINISH) ----
      if (!redMode && !finishing && st == EDGE_ALL_WHITE && floorMm > P.gapMm)
      { turnPhase = 1; turnStartDeg = angleDeg; reacqN = 0; }
    }

    if (turnPhase != 0)
    {
      // ---- TURN: pivot left; blind to 45 deg; at 80 deg drive ahead 25 mm; then pivot on ----
      float turned = fabs(angleDeg - turnStartDeg);
      if (turnPhase == 1 && turned >= TURN_FWD_DEG) { turnPhase = 2; fwdStartMm = odoMm; fwdStartMs = millis(); reacqN = 0; }
      if (turnPhase == 2 && (odoMm - fwdStartMm > TURN_FWD_MM || millis() - fwdStartMs > TURN_FWD_MS)) { turnPhase = 3; reacqN = 0; }
      bool ahead = (turnPhase == 2);
      wCmd = ahead ? 0.0f : -P.gain * SEARCH_W;
      base = ahead ? TURN_FWD_SPEED : P.corner;
      logSt = (turnPhase == 1 && turned < TURN_BLIND_DEG) ? 8 : ahead ? 7 : 9;
      // 11-29: from 80 deg on ANY edge ends the TURN, also one under the left sensors (ye ~ -18). The black box
      // showed the line found at -18 by 85 deg, then the car pivoted on to ~150 deg waiting for ye >= 2: pivoting
      // hardly moves the car sideways. Now FOLLOW takes over and arcs forward-left onto the edge.
      bool ok = turned >= TURN_BLIND_DEG && st == EDGE_OK &&
                ((trusted && (ahead || fabs(ye - P.target) <= TURN_TOL_MM)) || turned >= TURN_FWD_DEG);
      if (ok)
      {
        if (reacqN > 0 && fabs(ye - reacqYe) <= REACQ_MM) reacqN++;
        else { reacqN = 1; reacqYe = ye; }
        if (reacqN >= 2)
        {
          turnPhase = 0; edgeLost = false; reacqN = 0;
          thHat = 0; yHat = P.target - ye; floorMm = 0;
          // 11-30: a TURN right after the down-bridge (it got knocked off line there) must not count as a C-maze
          // corner, or FINISH comes one corner early and the last corner is not turned. The first real C-maze
          // corner is ~0.5 m after the bridge.
          if (redSegs >= 2 && odoMm - redExitMm > FIN_AFTER_RED_MM && ++turnsAfterRed >= FINISH_TURNS)
          { finishing = true; display.gotoXY(0, 1); display.print(F("finish")); }
        }
      }
      else reacqN = 0;
      if (turned > TURN_MAX_DEG) { stopRace(F("TURN?"), false); return; }
    }
    else
    {
      // ---- FOLLOW ----
      if (trusted)
      {
        if (edgeLost)                                // re-acquire: 2 agreeing readings
        {
          if (reacqN > 0 && fabs(ye - reacqYe) <= REACQ_MM) reacqN++;
          else { reacqN = 1; reacqYe = ye; }
          if (reacqN >= 2)
          {
            if (fabs(thHat) > RESET_TH || newLine) thHat = 0;
            newLine = false;
            yHat = (P.target - ye) - XS * thHat;
            edgeLost = false; reacqN = 0;
          }
        }
        else                                         // observer: correct (model z = y + XS*theta)
        {
          float r = (P.target - ye) - (yHat + XS * thHat);
          float L2 = WO * WO / vmm;                  // error poles s^2 + 1.4*WO*s + WO^2
          float L1 = 1.4f * WO - L2 * XS;
          yHat  += L1 * r * dt;
          thHat += L2 * r * dt;
        }
      }
      thHat = constrain(thHat, -TH_MAX, TH_MAX);
      float lqr = -(P.wn * P.wn / vmm) * yHat - 1.414f * P.wn * thHat;   // LQR = PD on the estimates

      // 11-29: one-sided readings now turn the car toward the edge:
      //   all tape -> the edge is further right -> ramped search right (+)
      //   untrusted edge (ye < -12: the line is under the left sensors) -> ramped search left (-).
      //   Before, the untrusted case only used the prediction: in the safehouse the line sat at ye -20 for
      //   0.3 s, the car never steered back, yHat ran to 127 and the next real reading flung it round.
      // In FINISH an untrusted edge does NOT steer left: crossing the yellow safehouse frame, the frame over
      // the black reads ~200-330 (< 500) under DN2..DN4 while DN1 is still black -> a fake edge at ye ~ -20.
      // There it only marks the edge lost (no yHat run-away) and the car goes straight until a real edge.
      bool untrusted = (st == EDGE_OK && !trusted);
      // 11-29: the left action is a gentle forward ARC (SLOW speed, fixed 40% turn rate), not a pivot: an edge
      // under DN1 means the car sits ~30 mm too far right, which only driving forward while turning can fix.
      int8_t sDir = (st == EDGE_ALL_BLACK) ? 1 : 0;
      if (untrusted) { edgeLost = true; reacqN = 0; }
      if (trusted)
        wCmd = edgeLost ? 0.0f : lqr;
      else if (untrusted)
        wCmd = finishing ? 0.0f : -0.4f * P.gain * SEARCH_W;
      else if (redMode && st == EDGE_ALL_WHITE)      // red mode, no red: turn toward where it was last seen
      { edgeLost = true; reacqN = 0; wCmd = redDir * P.gain * SEARCH_W; }
      else if (sDir != 0)
      {
        if (!edgeLost || sDir != searchDir) searchSinceMs = millis();
        searchDir = sDir;
        edgeLost = true; reacqN = 0;
        float ramp = min(1.0f, (millis() - searchSinceMs) / (float)SEARCH_RAMP_MS);
        wCmd = sDir * P.gain * SEARCH_W * (0.3f + 0.7f * ramp);
      }
      else                                           // frame, short floor: prediction only
        wCmd = edgeLost ? 0.0f : lqr;

      // speed: BASE centred, SLOW at 20 mm off or on floor / frame, CORNER while searching
      float vb = phase2 ? P.base2 : P.base;          // phase speed
      float vs = P.slow * vb / P.base;
      base = vb - (vb - vs) * min(1.0f, fabs(yHat) / SLOW_AT_MM);
      if (st == EDGE_ALL_WHITE || st == EDGE_FRAME || untrusted) base = vs;
      if (sDir != 0 || (redMode && edgeLost)) base = P.corner;
    }

    // omega -> wheel difference (left = base + diff). MIRROR out: car 1 uses -wCmd here.
    float diff = wCmd * TRACK_MM / (2 * MMS_PER_UNIT);

    if (millis() - logMs >= 20)                      // black box, every 20 ms
    {
      logMs = millis();
      LogRec &L = logBuf[logHead];
      L.st   = logSt;
      L.ye   = (st == EDGE_OK) ? (int8_t)constrain(ye, -127.0f, 127.0f) : 0;
      L.yh   = (int8_t)constrain(yHat, -127.0f, 127.0f);
      L.th   = (int8_t)constrain(thHat * 57.3f, -127.0f, 127.0f);
      L.w    = (int8_t)constrain(wCmd * 10.0f, -127.0f, 127.0f);
      L.base = (uint8_t)constrain(base, 0.0f, 255.0f);
      L.hd   = (int16_t)angleDeg;
      logHead = (logHead + 1) % LOG_N;
      if (logCount < LOG_N) logCount++;
    }
    motors.setSpeeds(constrain((int16_t)(base + diff), MIN_SPEED, MAX_SPEED),
                     constrain((int16_t)(base - diff), MIN_SPEED, MAX_SPEED));
  }
  stopRace(F("ABORT"), false);
}

// =====================================================================
// 7. SETUP AND LOOP
// =====================================================================
// Black box print: oldest first, 20 ms apart. st x10: 0 edge, 10 floor, 20 all tape, 30 frame, +40 red mode,
// 70 TURN driving ahead, 80 TURN blind, 90 TURN turning. ye/yh mm, th deg, w 0.1 rad/s (+ right), hd deg.
void dumpLog()
{
  uint8_t first = (logCount < LOG_N) ? 0 : logHead;
  for (uint8_t k = 0; k < logCount; k++)
  {
    const LogRec &L = logBuf[(first + k) % LOG_N];
    Serial.print(F("st:"));    Serial.print(L.st * 10);
    Serial.print(F(",ye:"));   Serial.print(L.ye);
    Serial.print(F(",yh:"));   Serial.print(L.yh);
    Serial.print(F(",th:"));   Serial.print(L.th);
    Serial.print(F(",w:"));    Serial.print(L.w);
    Serial.print(F(",base:")); Serial.print(L.base);
    Serial.print(F(",hd:"));   Serial.println(L.hd);
  }
  display.gotoXY(0, 2); display.print(F("log sent  "));
}

void setup()
{
  Serial.begin(115200);
  EEPROM.get(EEPROM_ADDR, P);
  if (P.magic != DEFAULTS.magic) P = DEFAULTS;
  if (P.bumpPct < 10 || P.bumpPct > 200) P.bumpPct = 50;
  if (P.base2 < 20 || P.base2 > 300) P.base2 = P.base;       // BASE2 added 11-29 at the end of the saved set
  if (P.bumpMs > 100) P.bumpMs = 0;
  display.setLayout11x4();
  display.clear();
  display.print(F("car 2"));
  display.gotoXY(0, 3); display.print(F("B = calib"));      // calibrate on the red/black/floor junction
  while (!buttonB.getSingleDebouncedPress())                 // calibration page: battery, live
  {
    uint16_t mv = readBatteryMillivolts();
    display.gotoXY(0, 1); display.print(F("batt ")); display.print(mv); display.print(F("mV "));
    delay(100);
  }
  delay(1000);
  for (uint8_t i = 0; i < 80; i++)                           // spin over tape, red and floor
  {
    motors.setSpeeds(i > 20 && i <= 60 ? -60 : 60, i > 20 && i <= 60 ? 60 : -60);
    lineSensors.calibrate();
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
  applyBumpPct();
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
    if (bumpSensors.leftIsPressed()) { gyroZero(300); runRace(); }   // bump left = go (re-zero the gyro)
    else if (buttonB.getSingleDebouncedPress()) { item = (item + 1) % N_ITEMS; showItem(); }
    else if (buttonA.getSingleDebouncedPress()) adjust(-1);
    else if (buttonC.getSingleDebouncedPress()) adjust(+1);
  }
  else if (state == STOP)
  {
    motors.setSpeeds(0, 0);
    if (buttonB.getSingleDebouncedPress()) enterWait();
    else if (buttonA.getSingleDebouncedPress()) dumpLog();
  }
}
