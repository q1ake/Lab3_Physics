#include "Experiments.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <random>

#include "Scenes.h"

namespace {

struct Out {
  std::ofstream f;
  explicit Out(const std::string& name) : f(name) {}
  void line(const char* fmt, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    std::cout << buf << "\n";
    f << buf << "\n";
  }
};

const Mode AllModes[3] = {Mode::Discrete, Mode::CCD, Mode::MultiRate};
const int AllHz[3] = {cfg::HzKey4, cfg::HzKey5, cfg::HzKey6};

double tunnelPercent(Mode mode, int hz, double v, int phases) {
  const double dt = 1.0 / hz;
  const double dtFast = mode == Mode::MultiRate ? dt / cfg::FastSubsteps : dt;
  const double stepLen = v * dtFast;
  int tunneled = 0;
  for (int i = 0; i < phases; ++i) {
    World w = buildTunnelProbe(v, 100.0 + (i + 0.37) / phases * stepLen);
    for (int s = 0; s < 400; ++s) {
      stepWorld(w, mode, dt);
      if (w.fast[0].tunneled || w.fast[0].hitTunnelWall) break;
    }
    tunneled += w.fast[0].tunneled;
  }
  return 100.0 * tunneled / phases;
}

double tunnelTheory(double v, double dtFast) {
  const double band = cfg::TunnelWallW + 2.0 * cfg::ProjRadius;
  return std::max(0.0, 1.0 - band / (v * dtFast)) * 100.0;
}

void runTunnel(Out& o) {
  o.line("=== 1. Tunneling (%d phases, wall %.0f px, r = %.0f px) ===",
         cfg::Phases, cfg::TunnelWallW, cfg::ProjRadius);
  o.line("Table A: v = %.0f px/s, %% of projectiles that tunneled",
         cfg::ProjSpeed);
  o.line("%-12s %6s %10s %10s %10s", "mode", "f,Hz", "s,px", "theory,%",
         "measured,%");
  for (Mode m : AllModes)
    for (int hz : AllHz) {
      const double dtFast =
          (m == Mode::MultiRate ? 1.0 / hz / cfg::FastSubsteps : 1.0 / hz);
      const double th =
          m == Mode::CCD ? 0.0 : tunnelTheory(cfg::ProjSpeed, dtFast);
      o.line("%-12s %6d %10.2f %10.1f %10.1f", modeName(m), hz,
             cfg::ProjSpeed * dtFast, th,
             tunnelPercent(m, hz, cfg::ProjSpeed, cfg::Phases));
    }
  o.line("");
  o.line(
      "Table B: speed dependence, base 60 Hz, %% tunneled (theory / measured)");
  o.line("%8s %18s %18s %10s", "v,px/s", "Discrete 60", "Multi-rate 60/240",
         "CCD");
  for (double v : cfg::ProbeSpeeds) {
    o.line("%8.0f %9.1f / %-6.1f %9.1f / %-6.1f %10.1f", v,
           tunnelTheory(v, 1.0 / 60),
           tunnelPercent(Mode::Discrete, 60, v, cfg::Phases),
           tunnelTheory(v, 1.0 / 60 / cfg::FastSubsteps),
           tunnelPercent(Mode::MultiRate, 60, v, cfg::Phases),
           tunnelPercent(Mode::CCD, 60, v, cfg::Phases));
  }
  o.line("Threshold speed of multi-rate v* = (w + 2r) / dt_fast = %.0f px/s",
         (cfg::TunnelWallW + 2.0 * cfg::ProjRadius) * 60.0 * cfg::FastSubsteps);

  o.line("");
  o.line("Table C: Tunnel scene, %d projectiles, 60 Hz (red = tunneled)",
         cfg::TunnelProjectiles);
  for (Mode m : AllModes) {
    World w = buildScene(SceneId::Tunnel);
    for (int s = 0; s < 40; ++s) stepWorld(w, m, 1.0 / 60);
    o.line("%-12s tunneled %d of %d", modeName(m), w.tunneledCount(),
           int(w.fast.size()));
  }
  o.line("");
}

uint64_t hashWorld(const World& w) {
  uint64_t h = 1469598103934665603ull;
  auto feed = [&](double d) {
    uint64_t u;
    std::memcpy(&u, &d, sizeof u);
    for (int i = 0; i < 8; ++i) {
      h ^= (u >> (8 * i)) & 0xFF;
      h *= 1099511628211ull;
    }
  };
  auto body = [&](const Body& b) {
    feed(b.pos.x);
    feed(b.pos.y);
    feed(b.vel.x);
    feed(b.vel.y);
  };
  for (const Body& b : w.statics) body(b);
  for (const Body& b : w.slow) body(b);
  for (const Body& b : w.fast) body(b);
  return h;
}

uint64_t simulateHash(Mode m, int hz, bool jitter, unsigned dtSeed) {
  World w = buildScene(SceneId::MultiRate);
  if (!jitter) {
    const int n = int(std::lround(cfg::ExpSimSeconds * hz));
    for (int i = 0; i < n; ++i) stepWorld(w, m, 1.0 / hz);
  } else {
    std::mt19937 g(dtSeed);
    double t = 0;
    while (t < cfg::ExpSimSeconds) {
      const double u = double(g() & 0xFFFFFFu) / 16777216.0;
      const double dt =
          cfg::DtJitterMin + u * (cfg::DtJitterMax - cfg::DtJitterMin);
      stepWorld(w, m, dt);
      t += dt;
    }
  }
  return hashWorld(w);
}

void runDeterminism(Out& o) {
  o.line(
      "=== 2. Determinism: FNV-1a hash of the state after %.0f s, Multi-rate "
      "scene, seed %u ===",
      cfg::ExpSimSeconds, cfg::Seed);
  o.line("%-12s %-34s %-6s %-34s %-6s", "mode", "fixed dt = 1/60, two runs",
         "same", "random dt 1/70..1/50, two runs", "same");
  for (Mode m : AllModes) {
    const uint64_t a1 = simulateHash(m, 60, false, 0),
                   a2 = simulateHash(m, 60, false, 0);
    const uint64_t b1 = simulateHash(m, 60, true, cfg::DetSeedA),
                   b2 = simulateHash(m, 60, true, cfg::DetSeedB);
    char s1[48], s2[48];
    std::snprintf(s1, sizeof s1, "%016llx / %016llx", (unsigned long long)a1,
                  (unsigned long long)a2);
    std::snprintf(s2, sizeof s2, "%016llx / %016llx", (unsigned long long)b1,
                  (unsigned long long)b2);
    o.line("%-12s %-34s %-6s %-34s %-6s", modeName(m), s1,
           a1 == a2 ? "yes" : "NO", s2, b1 == b2 ? "yes" : "NO");
  }
  o.line("");
}

struct Timing {
  double msPerStep;
  double contactsPerStep;
};

Timing measureStep(Mode m, int hz) {
  double best = 1e30, contacts = 0;
  for (int rep = 0; rep < cfg::TimingRepeats; ++rep) {
    World w = buildScene(SceneId::MultiRate);
    StepStats st;
    const int n = int(std::lround(cfg::ExpSimSeconds * hz));
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < n; ++i) stepWorld(w, m, 1.0 / hz, &st);
    const auto t1 = std::chrono::steady_clock::now();
    const double ms =
        std::chrono::duration<double, std::milli>(t1 - t0).count() / n;
    if (ms < best) {
      best = ms;
      contacts = double(st.ccdContacts) / n;
    }
  }
  return {best, contacts};
}

void runTiming(Out& o) {
  o.line(
      "=== 3. Physics step time, Multi-rate scene (%d static, %d slow, %d "
      "fast), %.0f s of simulation, min of %d runs ===",
      cfg::StaticCount, cfg::SlowCount, cfg::FastCount, cfg::ExpSimSeconds,
      cfg::TimingRepeats);
  o.line("%-12s %6s %11s %14s %14s %12s", "mode", "f,Hz", "ms/step",
         "ms per 1 s sim", "ms/frame@FPS", "contacts/step");
  for (Mode m : AllModes)
    for (int hz : AllHz) {
      const Timing t = measureStep(m, hz);
      o.line("%-12s %6d %11.4f %14.3f %14.4f %12.1f", modeName(m), hz,
             t.msPerStep, t.msPerStep * hz, t.msPerStep * hz / cfg::ExpRefFps,
             t.contactsPerStep);
    }
  o.line(
      "(ms/frame@FPS = ms/step * f / %.0f; for Multi-rate the fast bodies make "
      "%d substeps per step)",
      cfg::ExpRefFps, cfg::FastSubsteps);
  o.line("");
}

void runStack(Out& o) {
  o.line(
      "=== 4. Stack stability: %d balls r = %.0f px, %.0f s, metrics over the "
      "last %.0f s ===",
      cfg::StackRows * (cfg::StackRows + 1) / 2, cfg::StackRadius,
      cfg::StackSeconds, cfg::StackTailSeconds);
  o.line("%-12s %6s %12s %12s %14s %10s", "mode", "f,Hz", "sag,px",
         "mean|v|,px/s", "penetration,px", "result");
  for (Mode m : AllModes)
    for (int hz : AllHz) {
      World w = buildScene(SceneId::Stack);
      const double y0 = w.slow.back().pos.y;
      const int n = int(std::lround(cfg::StackSeconds * hz));
      const int tailStart = n - int(std::lround(cfg::StackTailSeconds * hz));
      double sagSum = 0, vSum = 0, maxPen = 0;
      long cnt = 0;
      for (int i = 0; i < n; ++i) {
        stepWorld(w, m, 1.0 / hz);
        if (i < tailStart) continue;
        sagSum += w.slow.back().pos.y - y0;
        double v = 0;
        for (const Body& b : w.slow) v += b.vel.length();
        vSum += v / w.slow.size();
        for (size_t a = 0; a < w.slow.size(); ++a)
          for (size_t b = a + 1; b < w.slow.size(); ++b) {
            const double pen = w.slow[a].r + w.slow[b].r -
                               (w.slow[a].pos - w.slow[b].pos).length();
            maxPen = std::max(maxPen, pen);
          }
        ++cnt;
      }
      const double sag = sagSum / cnt, mv = vSum / cnt;
      o.line("%-12s %6d %12.2f %12.1f %14.2f %10s", modeName(m), hz, sag, mv,
             maxPen,
             (std::fabs(sag) < cfg::StackMaxSag && mv < cfg::StackMaxMeanV)
                 ? "stands"
                 : "collapsed");
    }
  o.line(
      "(sag = how far the top ball moved down; stands if sag < %.0f px and "
      "mean|v| < %.0f px/s)",
      cfg::StackMaxSag, cfg::StackMaxMeanV);
  o.line("");
}

}  // namespace

void runAllExperiments(const std::string& outFile) {
  Out o(outFile);
  o.line("PZ3 experiments: e = %.2f, g = %.0f px/s^2, seed = %u",
         cfg::Restitution, cfg::Gravity, cfg::Seed);
  o.line("");
  runTunnel(o);
  runDeterminism(o);
  runTiming(o);
  runStack(o);
  o.line("Saved to %s", outFile.c_str());
}
