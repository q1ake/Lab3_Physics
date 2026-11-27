#pragma once
#include <vector>

#include "Config.h"
#include "Vec2.h"

enum class Mode { Discrete, CCD, MultiRate };
enum class Group { Static, Slow, Fast };

struct Body {
  Vec2 pos, prev, renderPrev, vel;
  real r = 1.0;
  real invMass = 0.0;
  Group group = Group::Slow;
  bool gravity = true;
  bool hitTunnelWall = false;
  bool tunneled = false;
};

struct Wall {
  real x0, y0, x1, y1;
  bool isTunnel = false;
};

struct StepStats {
  long ccdContacts = 0;
};

struct World {
  std::vector<Wall> walls;
  std::vector<Body> statics, slow, fast;
  real restitution = cfg::Restitution;
  real gravity = cfg::Gravity;
  int tunnelWall = -1;
  std::vector<Body*> scratch, scratch2;

  int dynamicCount() const { return int(slow.size() + fast.size()); }
  int tunneledCount() const;
};

void stepWorld(World& w, Mode mode, real dt, StepStats* stats = nullptr);
const char* modeName(Mode m);
