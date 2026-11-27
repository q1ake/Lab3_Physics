#include "Scenes.h"

#include <cstdint>
#include <random>

namespace {

struct Rng {
  std::mt19937 g;
  explicit Rng(unsigned seed) : g(seed) {}
  real next() { return real(g() & 0xFFFFFFu) / 16777216.0; }
  real range(real a, real b) { return a + (b - a) * next(); }
};

Body makeBody(Group grp, real x, real y, real r, real vx, real vy,
              bool gravity) {
  Body b;
  b.pos = b.prev = b.renderPrev = Vec2(x, y);
  b.vel = Vec2(vx, vy);
  b.r = r;
  b.group = grp;
  b.gravity = gravity;
  b.invMass = grp == Group::Static ? 0.0 : 1.0 / (cfg::MassPerRadiusSq * r * r);
  return b;
}

void addRoomWalls(World& w) {
  const real T = cfg::RoomWallThickness;
  const real W = cfg::WindowW, H = cfg::WindowH;
  w.walls.push_back({-T, -T, 0, H + T});
  w.walls.push_back({W, -T, W + T, H + T});
  w.walls.push_back({-T, -T, W + T, 0});
  w.walls.push_back({-T, H, W + T, H + T});
}

World buildRoom() {
  World w;
  addRoomWalls(w);
  for (int i = 0; i < cfg::RoomBalls; ++i)
    w.slow.push_back(makeBody(Group::Slow, cfg::RoomX[i], cfg::RoomY[i],
                              cfg::RoomR[i], cfg::RoomVX[i], cfg::RoomVY[i],
                              true));
  return w;
}

World buildTunnel() {
  World w;
  addRoomWalls(w);
  Wall tw{cfg::TunnelWallX, 0, cfg::TunnelWallX + cfg::TunnelWallW,
          real(cfg::WindowH), true};
  w.walls.push_back(tw);
  w.tunnelWall = int(w.walls.size()) - 1;
  const real stepLen = cfg::ProjSpeed / cfg::DefaultHz;
  for (int i = 0; i < cfg::TunnelProjectiles; ++i)
    w.fast.push_back(makeBody(
        Group::Fast, cfg::TunnelStartX + i * stepLen / cfg::TunnelProjectiles,
        cfg::TunnelFirstY + i * cfg::TunnelDeltaY, cfg::ProjRadius,
        cfg::ProjSpeed, 0.0, false));
  return w;
}

World buildMultiRate() {
  World w;
  addRoomWalls(w);
  Rng rng(cfg::Seed);
  for (int i = 0; i < cfg::StaticCount; ++i)
    w.statics.push_back(makeBody(Group::Static, cfg::StaticX[i],
                                 cfg::StaticY[i], cfg::StaticRadius, 0, 0,
                                 false));

  for (int i = 0; i < cfg::FastCount; ++i) {
    const real ang = (rng.next() - 0.5) * 2.0 * cfg::FastAngleSpread;
    w.fast.push_back(makeBody(Group::Fast, cfg::FastStartX,
                              cfg::FastFirstY + i * cfg::FastDeltaY,
                              cfg::ProjRadius, cfg::ProjSpeed * std::cos(ang),
                              cfg::ProjSpeed * std::sin(ang), false));
  }
  for (int i = 0; i < cfg::SlowCount; ++i) {
    Body cand;
    for (int tries = 0; tries < 2000; ++tries) {
      const real r = rng.range(cfg::SlowRadiusMin, cfg::SlowRadiusMax);
      const real x = rng.range(cfg::SlowAreaX0, cfg::SlowAreaX1);
      const real y = rng.range(cfg::SlowAreaY0, cfg::SlowAreaY1);
      bool ok = true;
      for (const Body& s : w.statics)
        if ((Vec2(x, y) - s.pos).length() < r + s.r + cfg::SlowGap) ok = false;
      for (const Body& s : w.slow)
        if ((Vec2(x, y) - s.pos).length() < r + s.r + cfg::SlowGap) ok = false;
      if (ok) {
        cand = makeBody(Group::Slow, x, y, r, 0, 0, true);
        break;
      }
    }
    cand.vel = Vec2(rng.range(-cfg::SlowSpeedMax, cfg::SlowSpeedMax),
                    rng.range(-cfg::SlowSpeedMax, cfg::SlowSpeedMax));
    w.slow.push_back(cand);
  }
  return w;
}

World buildStack() {
  World w;
  addRoomWalls(w);
  const real R = cfg::StackRadius, H = cfg::WindowH;
  const int rows = cfg::StackRows;
  for (int row = 0; row < rows; ++row) {
    const int n = rows - row;
    const real y = H - R - row * std::sqrt(3.0) * R;
    for (int j = 0; j < n; ++j) {
      const real x = cfg::StackCenterX + (j - (n - 1) / 2.0) * 2.0 * R;
      w.slow.push_back(makeBody(Group::Slow, x, y, R, 0, 0, true));
    }
  }
  const real xl = cfg::StackCenterX - (rows - 1) * R - R;
  const real xr = cfg::StackCenterX + (rows - 1) * R + R;
  w.walls.push_back({xl - cfg::StackSupportW, H - cfg::StackSupportH, xl, H});
  w.walls.push_back({xr, H - cfg::StackSupportH, xr + cfg::StackSupportW, H});
  return w;
}

}  // namespace

World buildScene(SceneId id) {
  switch (id) {
    case SceneId::Room:
      return buildRoom();
    case SceneId::Tunnel:
      return buildTunnel();
    case SceneId::MultiRate:
      return buildMultiRate();
    case SceneId::Stack:
      return buildStack();
  }
  return World();
}

const char* sceneName(SceneId id) {
  switch (id) {
    case SceneId::Room:
      return "Room";
    case SceneId::Tunnel:
      return "Tunnel";
    case SceneId::MultiRate:
      return "Multi-rate";
    case SceneId::Stack:
      return "Stack";
  }
  return "?";
}

World buildTunnelProbe(real speed, real x0) {
  World w;
  w.walls.push_back({cfg::TunnelWallX, -1000,
                     cfg::TunnelWallX + cfg::TunnelWallW, 1000, true});
  w.tunnelWall = 0;
  w.fast.push_back(
      makeBody(Group::Fast, x0, 0.0, cfg::ProjRadius, speed, 0.0, false));
  return w;
}
