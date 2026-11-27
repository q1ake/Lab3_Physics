#pragma once
#include "Physics.h"

enum class SceneId { Room, Tunnel, MultiRate, Stack };

World buildScene(SceneId id);
const char* sceneName(SceneId id);
World buildTunnelProbe(real speed, real x0);
