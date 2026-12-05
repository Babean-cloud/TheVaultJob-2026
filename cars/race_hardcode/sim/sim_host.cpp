// Runs hardcode.ino unchanged on a PC against the simulated car in sim_mock/. Built and run by sim_run.py:
//   zig c++ -std=c++17 -O2 -Isim_mock -DCAR=1 sim_host.cpp -o sim_car1.exe
//   sim_car1.exe sim_map.bin trace.csv x_px y_px heading_deg [name=value ...]
// name = a Params field (vMax, tScale, ...) or a simulation knob:
//   spdK spdKR encK gyroK bias track noise tau limit seed
#include "sim_mock/Pololu3piPlus32U4.h"
#include <cstdlib>
// SIMLOG=k (environment): per-tick log of segment k to sim_build/seglog.csv (estimator vs the true pose)
static FILE *segLog = nullptr;
static int segLogK = std::getenv("SIMLOG") ? std::atoi(std::getenv("SIMLOG")) : -1;
#define SIM_LOG(K_, S_, Y_, YT_, TH_, B_, C_, M_, H_, HF_) do { if ((int)(K_) == segLogK) { \
  if (!segLog) { segLog = std::fopen("sim_build/seglog.csv", "w"); \
    std::fprintf(segLog, "s,yHat,yT,th_deg,bHat,c,m,H,hF,v0,v1,v2,v3,v4,x_px,y_px,hd_true\n"); } \
  std::fprintf(segLog, "%.0f,%.1f,%.0f,%.2f,%.3f,%.1f,%d,%.1f,%.1f,%u,%u,%u,%u,%u,%.1f,%.1f,%.1f\n", \
    (double)(S_), (double)(Y_), (double)(YT_), (double)(TH_) * 57.2958, (double)(B_), (double)(C_), (int)(M_), \
    (double)(H_), (double)(HF_), v[0], v[1], v[2], v[3], v[4], sim::x / sim::MM_PER_PX, -sim::y / sim::MM_PER_PX, \
    sim::th * 57.2958); } } while (0)
#include "../hardcode.ino"

static bool simKnob(const char *k, double v)
{
  struct { const char *n; double *p; } knobs[] = {
    { "spdK", &sim::spdK }, { "spdKR", &sim::spdKR }, { "encK", &sim::encK }, { "gyroK", &sim::gyroK },
    { "bias", &sim::gyroBiasDps }, { "track", &sim::trackMm }, { "noise", &sim::sensorNoise },
    { "tau", &sim::tau }, { "limit", &sim::limitS } };
  for (auto &kn : knobs) if (!std::strcmp(k, kn.n)) { *kn.p = v; return true; }
  if (!std::strcmp(k, "seed")) { sim::rng.seed((unsigned)v); return true; }
  return false;
}

static bool param(const char *k, double v)
{
#define S(name) if (!std::strcmp(k, #name)) { P.name = (decltype(P.name))v; return true; }
  S(start) S(tScale) S(vMax) S(acc) S(vApp) S(preB) S(preE) S(preR) S(ride) S(win)
  S(turnW) S(tLead) S(wn10) S(redLvl)
#undef S
  return false;
}

int main(int argc, char **argv)
{
  if (argc < 6) { std::fprintf(stderr, "usage: map trace x_px y_px heading_deg [name=value ...]\n"); return 2; }
  FILE *f = std::fopen(argv[1], "rb");
  if (!f) { std::fprintf(stderr, "no map %s\n", argv[1]); return 2; }
  uint16_t wh[2];
  if (std::fread(wh, 2, 2, f) != 2) return 2;
  sim::W = wh[0]; sim::H = wh[1];
  sim::map.resize((size_t)sim::W * sim::H);
  if (std::fread(sim::map.data(), 2, sim::map.size(), f) != sim::map.size()) return 2;
  std::fclose(f);

  std::vector<std::pair<const char *, double>> ps;
  for (int i = 6; i < argc; i++)
  {
    char *eq = std::strchr(argv[i], '=');
    if (!eq) { std::fprintf(stderr, "bad arg %s\n", argv[i]); return 2; }
    *eq = 0;
    double v = std::atof(eq + 1);
    if (!simKnob(argv[i], v)) ps.push_back({ argv[i], v });
  }

  setup();                                         // battery page, calibration spin, gyro zero, WAIT
  for (int k = 0; k < 5; k++) { calMin[k] = 0; calMax[k] = 1000; }   // the mock reads 0..1000 already
  for (auto &p : ps) if (!param(p.first, p.second)) { std::fprintf(stderr, "unknown %s\n", p.first); return 2; }
  sim::x = std::atof(argv[3]) * sim::MM_PER_PX;     // put the car on the start (after the spin)
  sim::y = -std::atof(argv[4]) * sim::MM_PER_PX;
  sim::th = std::atof(argv[5]) / 57.2958;
  sim::vl = sim::vr = 0; sim::encL = sim::encR = 0; sim::cmdL = sim::cmdR = 0;
  sim::trace = std::fopen(argv[2], "w");
  std::fprintf(sim::trace, "t,x,y,hd,cl,cr\n");
  sim::startPress = true;                          // left bump = go
  loop();                                          // runs the race until it stops
  std::fclose(sim::trace);
  sim::trace = nullptr;
  dump();                                          // what A prints on the STOP screen
  std::printf("end_px,%.1f,%.1f\n", sim::x / sim::MM_PER_PX, -sim::y / sim::MM_PER_PX);
  std::printf("t0,%.4f\n", sim::tUs * 1e-6 - runMs * 1e-3);   // race start on the trace clock
  return 0;
}
