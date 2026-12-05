/* 30.530 2D - CAR 1: follows the tape's LEFT edge. No red. Written 11-29 from car2.ino (the version that
 * runs the whole lab track), without the mirror and without the red logic.
 *
 * Structure, menu, settings and version history: ../版本记录.txt   (comments do not use any flash)
 * Previous car 1: ../备份/car1_11-29_重写前.ino.txt
 *
 * Coordinates: "+" in ye / yHat / thHat / wCmd = LEFT (counter-clockwise). The followed side (left) is the
 * OUTER side, s[0] = DN1. Car 1 and car 2 are mirror images: what is a left turn for car 2 is a right turn here.
 *
 * Modes during a run:
 *   FOLLOW  edge -> observer -> LQR. All tape = ramped search LEFT (inner corner = left turn).
 *           Edge under the right sensors (ye < -12) = arc forward-right.
 *   TURN    tape really ended (floor for GAP mm) = outer corner = pivot RIGHT:
 *           blind to 45 deg, seek to 80 deg, drive ahead 25 mm (any edge from 80 deg ends it), turn on;
 *           give up at 150 deg ("TURN?").
 *   FINISH  after FIN TURNs (menu, default 6 = the right turns of car 1's route): no more TURN, edges under
 *           the right sensors do not steer (yellow safehouse frame), first bump stops.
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
const float SENSOR_Y[5] = { 30, 10, 0, -10, -30 };   // mm sideways, LEFT +: index 0..4 = DN1..DN5
const float XS = 38;                 // mm, sensor arc ahead of the wheel axle (average)
const float TRACK_MM = 89.2;         // wheel centre to centre
const float MMS_PER_UNIT = 3.75;     // motor command 400 = 1.5 m/s (spec)
const float MM_PER_COUNT = 0.3030;   // measured on the user's robot (1 m test); another robot: test again
const float GYRO_SCALE = 1.070;      // measured on the user's robot (4 x 90 test)
const float DEG2RAD = 0.0174533;

const int16_t MAX_SPEED = 250, MIN_SPEED = -120;   // the inner wheel may reverse
const float WO = 15.0;               // observer bandwidth rad/s
const float SLOW_AT_MM = 20;         // |yHat| at which the speed is down to SLOW
const float TRUST_LO_MM = -12;       // edge further inside (right) = DN4-DN5 dead zone / arc artifact: not trusted
const float REACQ_MM = 8;            // an edge is believed after 2 readings in a row within this
const float TH_MAX = 1.2;            // heading estimate limit rad (~70 deg)
const float RESET_TH = 0.8;          // edge found again with |th| above this = after a corner: th = 0
const float SEARCH_W = 8.0;          // search / TURN rate rad/s at GAIN 1
const uint16_t SEARCH_RAMP_MS = 150; // all-tape search: 30% -> 100% over this (a short drift stays gentle)
const uint16_t FRAME_LVL = 200;      // no tape but >= 2 sensors >= 200 = a frame over the line (same as car 2)
// 11-29: the extra frame tests tried today (longer GAP at the start, "brighter than floor", "280-499 grey")
// all delayed real corners and were removed: car 1 now measures exactly like car 2.
const uint32_t LOST_MS = 2500;       // only floor this long = lost: stop
const uint32_t BUMP_IGNORE_MS = 1000;// bumps ignored for the first second (the start bump)
const uint8_t BUMP_RELEASE_MS = 30;  // a press survives bounces shorter than this

const float TURN_BLIND_DEG = 45;     // TURN: readings ignored up to here
const float TURN_FWD_DEG = 80;       // TURN: no edge by here -> drive ahead; from here any edge ends the TURN
const float TURN_FWD_MM = 25;        // drive ahead this far ...
const uint16_t TURN_FWD_MS = 800;    // ... or this long
const int16_t TURN_FWD_SPEED = 50;   // driving ahead needs a real speed (15 does not move the car + vault)
const float TURN_TOL_MM = 10;        // TURN before 80 deg: ends on an edge within this of TARGET
const float TURN_MAX_DEG = 150;      // TURN: no edge by here -> stop "TURN?"

const bool PLAY_MUSIC = true;        // race day: true (music is scored)
// 12-03: chorus melody, bars 18-27 of the score (see ../tune_test). Loops seamlessly.
const char tune[] PROGMEM =
  "!T114 L16 O4"
  " cdfd a8ra8.g4. cdfd g8rg8.f8.ed8 cdfd f4g8e8.dc8.rc8 g4f2"
  " cdfd a8ra8.g4. cdfd >c4e8f8.ed8 cdfd f4g8e8.dc8.rc8 g4f2";

// =====================================================================
// 2. PARAMETERS TUNED ON THE ROBOT (WAIT menu, EEPROM address 0; car 2 uses 64)
// =====================================================================
struct Params
{
  uint16_t magic;
  int16_t base, slow, corner;        // speeds: clean edge / off edge, short floor, frame / all tape, TURN
  float wn;                          // controller bandwidth: k1 = wn^2/v, k2 = 1.414*wn
  float gain;                        // search / TURN rate = gain * 8 rad/s
  float gapMm;                       // this much floor = the tape really ended (outer corner -> TURN)
  float target;                      // where the LEFT edge sits, mm left of centre (10 = under DN2). Bigger =
                                     //   car further onto its tape (away from car 2). 8 = between DN2 and DN3
  uint8_t bumpMs;                    // a bump must last this long (filters the nose dip when braking)
  uint8_t finTurns;                  // FINISH after this many TURNs (car 1's route: 7 outer corners, then the safe house)
  float floorLvl[5];                 // (unused since 11-29; kept so the saved layout stays the same)
  int16_t base2;                     // straight speed after the switch point (C maze)
  uint8_t bumpPct;                   // 11-30: bump threshold = calibrated baseline x (100 + bumpPct)%; bigger = harder press
};
// 12-03: = the values tuned on the robot that evening (stable). FIN = 7 (verified 11-29: the 7th outer corner starts the finish)
const Params DEFAULTS = { 0xC1A3, 110, 110, 15, 7.0f, 0.7f, 16.0f, 18.0f, 20, 7,
                          { 150, 150, 150, 150, 150 }, 130, 65 };
const int EEPROM_ADDR = 0;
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
uint16_t v[5];                       // calibrated readings, v[0] = DN1 (left)
float odoMm = 0, angleDeg = 0, rateDps = 0;   // heading, left +
int16_t gyroOffset = 0;
uint16_t gyroLastUs = 0;
uint32_t ledMs = 0, screenMs = 0;
uint8_t turns = 0;                   // TURNs done this run (also shown on the STOP screen)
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
// Inside-out scan (from DN5 towards DN1): our tape = the black run nearest the inner (right) side, its outer
// end = the left edge, interpolated at 500; a patch beyond a floor gap is a neighbour lane.
EdgeRead measureEdge(float &ye)
{
  lineSensors.readCalibrated(v);
  uint16_t s[5];
  for (uint8_t k = 0; k < 5; k++) s[k] = v[k];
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
    return (n >= 2) ? EDGE_FRAME : EDGE_ALL_WHITE;
  }
  while (i > 0 && s[i - 1] >= 500) i--;
  if (i == 0) return EDGE_ALL_BLACK;
  ye = SENSOR_Y[i - 1] + (SENSOR_Y[i] - SENSOR_Y[i - 1]) * (500.0f - s[i - 1]) / (float)(s[i] - s[i - 1]);
  return EDGE_OK;
}

// =====================================================================
// 5. SCREENS AND MENU
// =====================================================================
// Phase speeds (11-29): the cars drive side by side, but in the M maze car 2's lane is ~41 % longer and in the
// C maze ~34 % shorter (lengths measured on the route drawing). BASE is the straight speed before the switch
// point, BASE2 after it; SLOW scales with it. Switch point = car 1's 7th right turn = car 2's 2nd red segment.
// STOP screen: "t" seconds to the switch point and for the whole run, to tune BASE / BASE2 until both cars match.
uint32_t runStartMs = 0, tPhaseMs = 0;
bool phase2 = false;

#define STOP_INFO F("turns ")
#define STOP_COUNT turns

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

// WAIT menu line 1: B = next, A = minus, C = plus
enum Item : uint8_t { IT_BASE, IT_BASE2, IT_SLOW, IT_CORNER, IT_WN, IT_GAIN, IT_GAP, IT_TARGET, IT_BUMPPCT, IT_BUMPMS, IT_FIN, N_ITEMS };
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
    case IT_FIN:    display.print(F("FIN    ")); display.print(P.finTurns); break;
  }
  display.print(F("    "));
}

void adjust(int8_t dir)
{
  switch (item)
  {
    case IT_BASE:   P.base     = constrain(P.base + 2 * dir, 20, 300); break;    // 12-03: step 2 (was 10) to fine-tune speed
    case IT_BASE2:  P.base2    = constrain(P.base2 + 2 * dir, 20, 300); break;
    case IT_SLOW:   P.slow     = constrain(P.slow + 2 * dir, 10, 200); break;
    case IT_CORNER: P.corner   = constrain(P.corner + 2 * dir, 0, 100); break;   // 12-03: step 2 (was 5)
    case IT_WN:     P.wn       = constrain(P.wn + 0.5f * dir, 1.0f, 20.0f); break;
    case IT_GAIN:   P.gain     = constrain(P.gain + 0.1f * dir, 0.1f, 1.0f); break;
    case IT_GAP:    P.gapMm    = constrain(P.gapMm + 2.0f * dir, 0.0f, 40.0f); break;
    case IT_TARGET: P.target   = constrain(P.target + 2.0f * dir, -10.0f, 30.0f); break;
    case IT_BUMPPCT: P.bumpPct = constrain(P.bumpPct + 5 * dir, 10, 200); applyBumpPct(); break;
    case IT_BUMPMS: P.bumpMs   = constrain(P.bumpMs + 5 * dir, 0, 100); break;
    case IT_FIN:    P.finTurns = constrain(P.finTurns + dir, 1, 20); break;
  }
  EEPROM.put(EEPROM_ADDR, P);
  showItem();
}

void enterWait()
{
  motors.setSpeeds(0, 0);
  state = WAIT;
  display.clear();
  display.print(F("car1 A- C+"));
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
  display.clear(); display.print(F("car 1 RUN"));

  float yHat = 0, thHat = 0;                 // observer: sideways offset mm, heading vs tape rad (left +)
  float floorMm = 0, lastOdo = 0, base = P.slow;
  uint32_t floorSinceMs = 0, logMs = 0, bumpSinceMs = 0, bumpRelMs = 0, searchSinceMs = 0, fwdStartMs = 0;
  logHead = 0; logCount = 0;
  bool edgeLost = true;                      // no believed edge yet (re-acquire first)
  uint8_t reacqN = 0;
  float reacqYe = 0;
  uint8_t turnPhase = 0;                     // 0 FOLLOW, 1 TURN turning, 2 TURN driving ahead, 3 TURN turning again
  float turnStartDeg = 0, fwdStartMm = 0;
  uint8_t shownTurns = 255;
  turns = 0;
  int8_t searchDir = 0;
  bool finishing = false;
  uint32_t lastUs = micros(), runStart = millis();
  runStartMs = runStart; tPhaseMs = 0; phase2 = false;

  while (!aborted)
  {
    service();
    uint32_t now = micros();
    float dt = min((now - lastUs) * 1e-6f, 0.05f);
    lastUs = now;
    float vmm = max(base * MMS_PER_UNIT, 100.0f);    // speed for the gains
    float w = rateDps * DEG2RAD;
    float dOdo = max(odoMm - lastOdo, 0.0f);
    lastOdo = odoMm;

    if (turns != shownTurns)                         // RUN screen line 2: TURNs done (FINISH after FIN)
    { shownTurns = turns; display.gotoXY(0, 2); display.print(F("turns ")); display.print(turns); display.print(' '); }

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
    bool trusted = (st == EDGE_OK) && ye >= TRUST_LO_MM;
    bool untrusted = (st == EDGE_OK) && !trusted;
    float wCmd = 0;
    uint8_t logSt = st;

    if (turnPhase == 0)
    {
      // ---- floor counter (only a trusted edge or all tape resets it) and stops ----
      if (st == EDGE_ALL_WHITE) floorMm += dOdo;
      // 11-29: a frame reading also resets it. Pushing the car over the blue / yellow frames (black/floor-only
      // calibration) showed: grey edge -> 1-2 steps of "floor" (the stroke reads 0 like floor) -> F -> black.
      // A real corner never shows F after its floor. With GAP > the stroke's floor stretch (~10-15 mm) a
      // frame can then never start a TURN.
      else if (trusted || st == EDGE_ALL_BLACK || st == EDGE_FRAME) floorMm = 0;
      if (st == EDGE_ALL_WHITE) { if (floorSinceMs == 0) floorSinceMs = millis(); } else floorSinceMs = 0;
      if (floorSinceMs != 0 && millis() - floorSinceMs > LOST_MS) { stopRace(F("LOST"), false); return; }

      // ---- outer corner (right for car 1): the tape really ended -> TURN ----
      if (!finishing && st == EDGE_ALL_WHITE && floorMm > P.gapMm)
      { turnPhase = 1; turnStartDeg = angleDeg; reacqN = 0; }
    }

    if (turnPhase != 0)
    {
      // ---- TURN: pivot right; blind to 45 deg; at 80 deg drive ahead; any edge from 80 deg ends it ----
      float turned = fabs(angleDeg - turnStartDeg);
      if (turnPhase == 1 && turned >= TURN_FWD_DEG) { turnPhase = 2; fwdStartMm = odoMm; fwdStartMs = millis(); reacqN = 0; }
      if (turnPhase == 2 && (odoMm - fwdStartMm > TURN_FWD_MM || millis() - fwdStartMs > TURN_FWD_MS)) { turnPhase = 3; reacqN = 0; }
      bool ahead = (turnPhase == 2);
      wCmd = ahead ? 0.0f : -P.gain * SEARCH_W;      // right = negative
      base = ahead ? TURN_FWD_SPEED : P.corner;
      logSt = (turnPhase == 1 && turned < TURN_BLIND_DEG) ? 8 : ahead ? 7 : 9;
      bool ok = turned >= TURN_BLIND_DEG && st == EDGE_OK &&
                ((trusted && (ahead || fabs(ye - P.target) <= TURN_TOL_MM)) || turned >= TURN_FWD_DEG);
      if (ok)
      {
        if (reacqN > 0 && fabs(ye - reacqYe) <= REACQ_MM) reacqN++;
        else { reacqN = 1; reacqYe = ye; }
        if (reacqN >= 2)
        {
          turnPhase = 0; edgeLost = !trusted; reacqN = 0;
          thHat = 0; yHat = P.target - ye; floorMm = 0;
          if (++turns >= P.finTurns)
          { finishing = true; phase2 = true; tPhaseMs = millis() - runStartMs; display.gotoXY(0, 1); display.print(F("finish")); }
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
            if (fabs(thHat) > RESET_TH) thHat = 0;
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

      // all tape -> the edge is further left -> ramped search left (+)
      // edge under the right sensors (untrusted) -> arc forward-right (in FINISH: straight, yellow frame)
      int8_t sDir = (st == EDGE_ALL_BLACK) ? 1 : 0;
      if (untrusted) { edgeLost = true; reacqN = 0; }
      if (trusted)
        wCmd = edgeLost ? 0.0f : lqr;
      else if (untrusted)
        wCmd = finishing ? 0.0f : -0.4f * P.gain * SEARCH_W;
      else if (sDir != 0)
      {
        if (!edgeLost || sDir != searchDir) searchSinceMs = millis();
        searchDir = sDir;
        edgeLost = true; reacqN = 0;
        float ramp = min(1.0f, (millis() - searchSinceMs) / (float)SEARCH_RAMP_MS);
        wCmd = P.gain * SEARCH_W * (0.3f + 0.7f * ramp);
      }
      else                                           // frame, short floor: prediction only
        wCmd = edgeLost ? 0.0f : lqr;

      // speed: BASE centred, SLOW at 20 mm off, on floor / frame or arcing, CORNER while searching
      float vb = phase2 ? P.base2 : P.base;          // phase speed
      float vs = P.slow * vb / P.base;
      base = vb - (vb - vs) * min(1.0f, fabs(yHat) / SLOW_AT_MM);
      if (st == EDGE_ALL_WHITE || st == EDGE_FRAME || untrusted) base = vs;
      if (sDir != 0) base = P.corner;
    }

    // omega -> wheel difference: omega = (vR - vL)/W, left = base + diff
    float diff = -wCmd * TRACK_MM / (2 * MMS_PER_UNIT);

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
// Black box print: oldest first, 20 ms apart. st x10: 0 edge, 10 floor, 20 all tape, 30 frame,
// 70 TURN driving ahead, 80 TURN blind, 90 TURN turning. ye/yh mm, th deg, w 0.1 rad/s (+ left), hd deg.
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
  if (P.base2 < 20 || P.base2 > 300) P.base2 = P.base;       // BASE2 added 11-29 at the end of the saved set
  if (P.bumpPct < 10 || P.bumpPct > 200) P.bumpPct = 50;       // BUMP % added 11-30
  display.setLayout11x4();
  display.clear();
  display.print(F("car 1"));
  display.gotoXY(0, 3); display.print(F("B = calib"));
  while (!buttonB.getSingleDebouncedPress())                 // calibration page: battery, live
  {
    uint16_t mv = readBatteryMillivolts();
    display.gotoXY(0, 1); display.print(F("batt ")); display.print(mv); display.print(F("mV "));
    delay(100);
  }
  delay(1000);
  for (uint8_t i = 0; i < 80; i++)                           // spin over tape and floor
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
