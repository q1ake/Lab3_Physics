#include "Physics.h"

#include <algorithm>
#include <limits>

namespace {

constexpr real Inf = std::numeric_limits<real>::infinity();

void integrate(Body& b, real dt, real g) {
  b.prev = b.pos;
  if (b.gravity) b.vel.y += g * dt;
  b.pos += b.vel * dt;
}

void resolveWallDiscrete(Body& b, const Wall& w, real e, bool impulse = true) {
  const real cx = std::clamp(b.pos.x, w.x0, w.x1);
  const real cy = std::clamp(b.pos.y, w.y0, w.y1);
  const Vec2 d(b.pos.x - cx, b.pos.y - cy);
  const real d2 = d.lengthSq();
  const bool inside =
      b.pos.x > w.x0 && b.pos.x < w.x1 && b.pos.y > w.y0 && b.pos.y < w.y1;
  if (!inside && d2 >= b.r * b.r) return;

  const int sx = b.prev.x < w.x0 ? -1 : (b.prev.x > w.x1 ? 1 : 0);
  const int sy = b.prev.y < w.y0 ? -1 : (b.prev.y > w.y1 ? 1 : 0);
  Vec2 n;
  if (sx != 0 && sy == 0) {
    n = Vec2(sx, 0);
    b.pos.x = sx < 0 ? w.x0 - b.r : w.x1 + b.r;
  } else if (sy != 0 && sx == 0) {
    n = Vec2(0, sy);
    b.pos.y = sy < 0 ? w.y0 - b.r : w.y1 + b.r;
  } else if (!inside && d2 > 0.0) {
    const real dist = std::sqrt(d2);
    n = d / dist;
    b.pos = Vec2(cx, cy) + n * b.r;
  } else {
    const real dl = b.pos.x - w.x0, dr = w.x1 - b.pos.x;
    const real dtp = b.pos.y - w.y0, dbt = w.y1 - b.pos.y;
    real best = dl;
    n = Vec2(-1, 0);
    b.pos.x = w.x0 - b.r;
    if (dr < best) {
      best = dr;
      n = Vec2(1, 0);
      b.pos.x = w.x1 + b.r;
    }
    if (dtp < best) {
      best = dtp;
      n = Vec2(0, -1);
      b.pos.x = std::clamp(b.pos.x, w.x0, w.x1);
      b.pos.y = w.y0 - b.r;
    }
    if (dbt < best) {
      best = dbt;
      n = Vec2(0, 1);
      b.pos.x = std::clamp(b.pos.x, w.x0, w.x1);
      b.pos.y = w.y1 + b.r;
    }
  }
  if (w.isTunnel) b.hitTunnelWall = true;
  if (!impulse) return;
  const real vn = dot(b.vel, n);
  if (vn < 0.0) b.vel -= n * ((1.0 + e) * vn);
}

void applyImpulse(Body& a, Body& b, const Vec2& n, real e) {
  const real vn = dot(a.vel - b.vel, n);
  if (vn >= 0.0) return;
  const real invSum = a.invMass + b.invMass;
  if (invSum <= 0.0) return;
  const real j = -(1.0 + e) * vn / invSum;
  a.vel += n * (j * a.invMass);
  b.vel -= n * (j * b.invMass);
}

void resolvePairDiscrete(Body& a, Body& b, real e, bool moveA, bool moveB,
                         bool impulse = true) {
  const Vec2 d = a.pos - b.pos;
  const real R = a.r + b.r;
  const real d2 = d.lengthSq();
  if (d2 >= R * R) return;
  const real dist = std::sqrt(d2);
  const Vec2 n = dist > 1e-12 ? d / dist : Vec2(0, -1);
  const real depth = R - dist;
  const real wa = moveA ? a.invMass : 0.0;
  const real wb = moveB ? b.invMass : 0.0;
  const real sum = wa + wb;
  if (sum > 0.0) {
    a.pos += n * (depth * wa / sum);
    b.pos -= n * (depth * wb / sum);
  }
  if (impulse) applyImpulse(a, b, n, e);
}

void collideDiscrete(World& w, std::vector<Body*>& list) {
  for (Body* b : list) {
    for (const Wall& wl : w.walls) resolveWallDiscrete(*b, wl, w.restitution);
    for (Body& s : w.statics)
      resolvePairDiscrete(*b, s, w.restitution, true, false);
  }
  for (size_t i = 0; i < list.size(); ++i)
    for (size_t j = i + 1; j < list.size(); ++j)
      resolvePairDiscrete(*list[i], *list[j], w.restitution, true, true);
}

void collideFastSub(World& w) {
  for (Body& f : w.fast) {
    for (const Wall& wl : w.walls) resolveWallDiscrete(f, wl, w.restitution);
    for (Body& s : w.statics)
      resolvePairDiscrete(f, s, w.restitution, true, false);
    for (Body& sl : w.slow)
      resolvePairDiscrete(f, sl, w.restitution, true, false);
  }
  for (size_t i = 0; i < w.fast.size(); ++i)
    for (size_t j = i + 1; j < w.fast.size(); ++j)
      resolvePairDiscrete(w.fast[i], w.fast[j], w.restitution, true, true);
}

bool sweepCircleCircle(const Vec2& p1, const Vec2& v1, real r1, const Vec2& p2,
                       const Vec2& v2, real r2, real maxT, real& t) {
  const Vec2 dp = p1 - p2, dv = v1 - v2;
  const real R = r1 + r2;
  const real a = dot(dv, dv);
  const real b = 2.0 * dot(dp, dv);
  const real c = dot(dp, dp) - R * R;
  if (b >= 0.0) return false;
  if (c <= 0.0) {
    t = 0.0;
    return true;
  }
  const real D = b * b - 4.0 * a * c;
  if (D < 0.0) return false;
  t = 2.0 * c / (-b + std::sqrt(D));
  return t <= maxT;
}

bool sweepCircleWall(const Vec2& p, const Vec2& v, real r, const Wall& w,
                     real maxT, real& tHit, Vec2& n) {
  const real minx = w.x0 - r, maxx = w.x1 + r, miny = w.y0 - r, maxy = w.y1 + r;
  if (p.x > minx && p.x < maxx && p.y > miny && p.y < maxy) {
    real best = p.x - minx;
    n = Vec2(-1, 0);
    if (maxx - p.x < best) {
      best = maxx - p.x;
      n = Vec2(1, 0);
    }
    if (p.y - miny < best) {
      best = p.y - miny;
      n = Vec2(0, -1);
    }
    if (maxy - p.y < best) {
      best = maxy - p.y;
      n = Vec2(0, 1);
    }
    if (dot(v, n) < 0.0) {
      tHit = 0.0;
      return true;
    }
    return false;
  }
  real tx0 = -Inf, tx1 = Inf, ty0 = -Inf, ty1 = Inf;
  if (v.x == 0.0) {
    if (p.x <= minx || p.x >= maxx) return false;
  } else {
    tx0 = (minx - p.x) / v.x;
    tx1 = (maxx - p.x) / v.x;
    if (tx0 > tx1) std::swap(tx0, tx1);
  }
  if (v.y == 0.0) {
    if (p.y <= miny || p.y >= maxy) return false;
  } else {
    ty0 = (miny - p.y) / v.y;
    ty1 = (maxy - p.y) / v.y;
    if (ty0 > ty1) std::swap(ty0, ty1);
  }
  const real tEnter = std::max(tx0, ty0);
  const real tExit = std::min(tx1, ty1);
  if (tEnter > tExit || tExit <= 0.0 || tEnter < 0.0 || tEnter > maxT)
    return false;
  if (tx0 >= ty0)
    n = Vec2(v.x > 0.0 ? -1 : 1, 0);
  else
    n = Vec2(0, v.y > 0.0 ? -1 : 1);
  tHit = tEnter;
  return true;
}

struct Contact {
  real t = Inf;
  Body* a = nullptr;
  Body* b = nullptr;
  const Wall* wall = nullptr;
  Vec2 n;
};

void stepCCD(World& w, real dt, StepStats* stats) {
  std::vector<Body*>& list = w.scratch;
  list.clear();
  for (Body& b : w.slow) list.push_back(&b);
  for (Body& b : w.fast) list.push_back(&b);
  for (Body* b : list) {
    b->prev = b->pos;
    if (b->gravity) b->vel.y += w.gravity * dt;
  }

  real remaining = dt;
  int iter = 0;
  while (remaining > 0.0 && iter < cfg::MaxCcdIterations) {
    Contact best;
    for (size_t i = 0; i < list.size(); ++i) {
      Body& a = *list[i];
      real t;
      Vec2 n;
      for (const Wall& wl : w.walls)
        if (sweepCircleWall(a.pos, a.vel, a.r, wl, remaining, t, n) &&
            t < best.t) {
          best.t = t;
          best.a = &a;
          best.b = nullptr;
          best.wall = &wl;
          best.n = n;
        }
      for (Body& s : w.statics)
        if (sweepCircleCircle(a.pos, a.vel, a.r, s.pos, Vec2(), s.r, remaining,
                              t) &&
            t < best.t) {
          best.t = t;
          best.a = &a;
          best.b = &s;
          best.wall = nullptr;
          best.n = (a.pos + a.vel * t) - s.pos;
        }
      for (size_t j = i + 1; j < list.size(); ++j) {
        Body& o = *list[j];
        if (sweepCircleCircle(a.pos, a.vel, a.r, o.pos, o.vel, o.r, remaining,
                              t) &&
            t < best.t) {
          best.t = t;
          best.a = &a;
          best.b = &o;
          best.wall = nullptr;
          best.n = (a.pos + a.vel * t) - (o.pos + o.vel * t);
        }
      }
    }
    if (!best.a) break;

    for (Body* b : list) b->pos += b->vel * best.t;
    remaining -= best.t;
    if (best.wall) {
      const real vn = dot(best.a->vel, best.n);
      if (vn < 0.0) best.a->vel -= best.n * ((1.0 + w.restitution) * vn);
      if (best.wall->isTunnel) best.a->hitTunnelWall = true;
    } else {
      const real len = best.n.length();
      const Vec2 n = len > 1e-12 ? best.n / len : Vec2(0, -1);
      applyImpulse(*best.a, *best.b, n, w.restitution);
    }
    ++iter;
    if (stats) ++stats->ccdContacts;
  }
  if (remaining > 0.0)
    for (Body* b : list) b->pos += b->vel * remaining;

  if (iter >= cfg::MaxCcdIterations) {
    for (Body* b : list) {
      for (const Wall& wl : w.walls)
        resolveWallDiscrete(*b, wl, w.restitution, false);
      for (Body& s : w.statics)
        resolvePairDiscrete(*b, s, w.restitution, true, false, false);
    }
    for (size_t i = 0; i < list.size(); ++i)
      for (size_t j = i + 1; j < list.size(); ++j)
        resolvePairDiscrete(*list[i], *list[j], w.restitution, true, true,
                            false);
  }
}

void stepDiscrete(World& w, real dt) {
  std::vector<Body*>& list = w.scratch;
  list.clear();
  for (Body& b : w.slow) list.push_back(&b);
  for (Body& b : w.fast) list.push_back(&b);
  for (Body* b : list) integrate(*b, dt, w.gravity);
  collideDiscrete(w, list);
}

void stepMultiRate(World& w, real dt, StepStats*) {
  const real dtf = dt / cfg::FastSubsteps;
  for (int s = 0; s < cfg::FastSubsteps; ++s) {
    for (Body& f : w.fast) integrate(f, dtf, w.gravity);
    collideFastSub(w);
  }
  std::vector<Body*>& list = w.scratch;
  list.clear();
  for (Body& b : w.slow) list.push_back(&b);
  for (Body* b : list) integrate(*b, dt, w.gravity);
  collideDiscrete(w, list);
}

void updateTunnelFlags(World& w) {
  if (w.tunnelWall < 0) return;
  const Wall& wl = w.walls[size_t(w.tunnelWall)];
  auto check = [&](std::vector<Body>& v) {
    for (Body& b : v)
      if (!b.hitTunnelWall && b.pos.x > wl.x1) b.tunneled = true;
  };
  check(w.slow);
  check(w.fast);
}

}  // namespace

int World::tunneledCount() const {
  int n = 0;
  for (const Body& b : slow) n += b.tunneled;
  for (const Body& b : fast) n += b.tunneled;
  return n;
}

void stepWorld(World& w, Mode mode, real dt, StepStats* stats) {
  for (Body& b : w.slow) b.renderPrev = b.pos;
  for (Body& b : w.fast) b.renderPrev = b.pos;
  switch (mode) {
    case Mode::Discrete:
      stepDiscrete(w, dt);
      break;
    case Mode::CCD:
      stepCCD(w, dt, stats);
      break;
    case Mode::MultiRate:
      stepMultiRate(w, dt, stats);
      break;
  }
  updateTunnelFlags(w);
}

const char* modeName(Mode m) {
  switch (m) {
    case Mode::Discrete:
      return "Discrete";
    case Mode::CCD:
      return "CCD";
    case Mode::MultiRate:
      return "Multi-rate";
  }
  return "?";
}
