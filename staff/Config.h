#pragma once
#include <array>

namespace cfg {

inline constexpr unsigned WindowW = 1280;
inline constexpr unsigned WindowH = 720;
inline constexpr bool VSync = true;
inline constexpr double MaxFrameTime = 0.25;
inline constexpr double HudAverageTime = 0.5;
inline constexpr unsigned HudFontSize = 15;

inline constexpr double Gravity = 980.0;
inline constexpr double Restitution = 0.8;
inline constexpr double MassPerRadiusSq = 1.0;
inline constexpr int MaxCcdIterations = 100;
inline constexpr int FastSubsteps = 4;
inline constexpr double RoomWallThickness = 100.0;

inline constexpr int DefaultHz = 60;
inline constexpr int HzKey4 = 60;
inline constexpr int HzKey5 = 120;
inline constexpr int HzKey6 = 240;

inline constexpr double ProjSpeed = 2000.0;
inline constexpr double ProjRadius = 5.0;
inline constexpr double TunnelWallX = 640.0;
inline constexpr double TunnelWallW = 10.0;
inline constexpr int TunnelProjectiles = 10;
inline constexpr double TunnelStartX = 100.0;
inline constexpr double TunnelFirstY = 80.0;
inline constexpr double TunnelDeltaY = 56.0;

inline constexpr int RoomBalls = 5;
inline constexpr std::array<double, RoomBalls> RoomR = {15, 20, 25, 30, 35};
inline constexpr std::array<double, RoomBalls> RoomX = {200, 420, 640, 860,
                                                        1080};
inline constexpr std::array<double, RoomBalls> RoomY = {150, 250, 120, 250,
                                                        150};
inline constexpr std::array<double, RoomBalls> RoomVX = {150, -120, 0, 100,
                                                         -180};
inline constexpr std::array<double, RoomBalls> RoomVY = {0, -50, 0, 80, 0};

inline constexpr unsigned Seed = 12345;
inline constexpr int StaticCount = 6;
inline constexpr double StaticRadius = 40.0;
inline constexpr std::array<double, StaticCount> StaticX = {260,  520, 760,
                                                            1000, 400, 1100};
inline constexpr std::array<double, StaticCount> StaticY = {260, 430, 220,
                                                            420, 600, 620};
inline constexpr int SlowCount = 40;
inline constexpr double SlowRadiusMin = 12.0;
inline constexpr double SlowRadiusMax = 20.0;
inline constexpr double SlowSpeedMax = 150.0;
inline constexpr double SlowAreaX0 = 120.0, SlowAreaX1 = 1220.0;
inline constexpr double SlowAreaY0 = 40.0, SlowAreaY1 = 500.0;
inline constexpr double SlowGap = 2.0;
inline constexpr int FastCount = 5;
inline constexpr double FastStartX = 60.0;
inline constexpr double FastFirstY = 100.0;
inline constexpr double FastDeltaY = 130.0;
inline constexpr double FastAngleSpread = 0.15;

inline constexpr int StackRows = 8;
inline constexpr double StackRadius = 20.0;
inline constexpr double StackCenterX = 640.0;
inline constexpr double StackSupportW = 20.0;
inline constexpr double StackSupportH = 100.0;
inline constexpr double StackSeconds = 5.0;
inline constexpr double StackTailSeconds = 1.0;
inline constexpr double StackMaxSag = 10.0;
inline constexpr double StackMaxMeanV = 20.0;

inline constexpr int Phases = 100;
inline constexpr std::array<double, 7> ProbeSpeeds = {1000, 2000, 3000, 4000,
                                                      5000, 6000, 8000};
inline constexpr double ExpSimSeconds = 10.0;
inline constexpr double DtJitterMin = 1.0 / 70.0;
inline constexpr double DtJitterMax = 1.0 / 50.0;
inline constexpr unsigned DetSeedA = 111;
inline constexpr unsigned DetSeedB = 222;
inline constexpr int TimingRepeats = 3;
inline constexpr double ExpRefFps = 165.0;

}  // namespace cfg
