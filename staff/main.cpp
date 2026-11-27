#include <SFML/Graphics.hpp>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <iostream>
#include <optional>
#include <string>

#include "Config.h"
#include "Experiments.h"
#include "Physics.h"
#include "Scenes.h"

namespace {

using Clock = std::chrono::steady_clock;

struct HudStats {
  double physSec = 0, elapsed = 0;
  long steps = 0, contacts = 0;
  int frames = 0;
  double msFrame = 0, stepsFrame = 0, fastFrame = 0, contactsStep = 0, fps = 0;
  void resetAccum() {
    physSec = elapsed = 0;
    steps = contacts = 0;
    frames = 0;
  }
};

struct App {
  SceneId scene = SceneId::Tunnel;
  Mode mode = Mode::Discrete;
  int hz = cfg::DefaultHz;
  World world;
  double acc = 0.0;
  bool paused = false, interp = true, stepOnce = false;
  HudStats hud;

  void reset() {
    world = buildScene(scene);
    acc = 0.0;
    hud.resetAccum();
  }
};

Vec2 drawPos(const Body& b, double alpha, bool interp) {
  return interp ? b.renderPrev + (b.pos - b.renderPrev) * alpha : b.pos;
}

bool loadFont(sf::Font& font) {
  const char* candidates[] = {
      "C:/Windows/Fonts/consola.ttf", "C:/Windows/Fonts/arial.ttf",
      "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
      "/System/Library/Fonts/Menlo.ttc", "font.ttf"};
  for (const char* p : candidates)
    if (font.openFromFile(p)) return true;
  return false;
}

std::string hudText(const App& a) {
  char buf[1024];
  const HudStats& h = a.hud;
  const int k = cfg::FastSubsteps;
  std::string s;
  std::snprintf(buf, sizeof buf, "Scene: %s   Mode: %s   Physics: %d Hz",
                sceneName(a.scene), modeName(a.mode), a.hz);
  s += buf;
  if (a.mode == Mode::MultiRate) {
    std::snprintf(buf, sizeof buf, "   Fast: %d Hz (x%d substeps)", a.hz * k,
                  k);
    s += buf;
  }
  s += "\n";
  std::snprintf(buf, sizeof buf, "ms/frame: %.3f   steps/frame: %.2f   ",
                h.msFrame, h.stepsFrame);
  s += buf;
  if (a.mode == Mode::MultiRate)
    std::snprintf(buf, sizeof buf, "fast steps/frame: %.2f\n", h.fastFrame);
  else
    std::snprintf(buf, sizeof buf, "fast steps/frame: -\n");
  s += buf;
  std::snprintf(buf, sizeof buf,
                "FPS: %.0f   CCD contacts/step: %.1f   Interpolation: %s%s\n",
                h.fps, h.contactsStep, a.interp ? "ON" : "OFF",
                a.paused ? "   [PAUSED]" : "");
  s += buf;
  std::snprintf(
      buf, sizeof buf,
      "Bodies: %zu static + %zu slow + %zu fast   e = %.2f   v = %.0f px/s\n",
      a.world.statics.size(), a.world.slow.size(), a.world.fast.size(),
      a.world.restitution, cfg::ProjSpeed);
  s += buf;
  if (a.world.tunnelWall >= 0) {
    std::snprintf(buf, sizeof buf, "Tunneled: %d / %zu\n",
                  a.world.tunneledCount(), a.world.fast.size());
    s += buf;
  }
  return s;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc > 1 && std::string(argv[1]) == "--experiments") {
    runAllExperiments("experiments.txt");
    return 0;
  }

  sf::RenderWindow window(sf::VideoMode({cfg::WindowW, cfg::WindowH}),
                          "PZ3: CCD vs Multi-rate");
  window.setVerticalSyncEnabled(cfg::VSync);

  sf::Font font;
  const bool hasFont = loadFont(font);
  if (!hasFont)
    std::cout << "Font not found: HUD is printed to the console only.\n";
  std::optional<sf::Text> hudText_, helpText_;
  if (hasFont) {
    hudText_.emplace(font, "", cfg::HudFontSize);
    hudText_->setPosition({8.f, 6.f});
    hudText_->setFillColor(sf::Color(240, 230, 255));
    helpText_.emplace(
        font,
        "1 Room  2 Tunnel  3 Multi-rate  S Stack | D Discrete  C CCD  M "
        "Multi-rate | 4/5/6 = 60/120/240 Hz | "
        "P pause  N step  I interp  R reset  T experiments  Esc quit",
        13);
    helpText_->setPosition({8.f, float(cfg::WindowH) - 22.f});
    helpText_->setFillColor(sf::Color(165, 145, 195));
  }

  App app;
  app.reset();

  sf::CircleShape circle;
  circle.setPointCount(40);
  sf::RectangleShape rect;
  sf::RectangleShape border(
      sf::Vector2f(float(cfg::WindowW) - 2.f, float(cfg::WindowH) - 2.f));
  border.setPosition({1.f, 1.f});
  border.setFillColor(sf::Color::Transparent);
  border.setOutlineThickness(1.f);
  border.setOutlineColor(sf::Color(100, 70, 130));

  int expState = 0;
  auto last = Clock::now();

  while (window.isOpen()) {
    while (const std::optional event = window.pollEvent()) {
      if (event->is<sf::Event::Closed>()) {
        window.close();
        continue;
      }
      const auto* key = event->getIf<sf::Event::KeyPressed>();
      if (!key) continue;
      bool needReset = false;
      switch (key->code) {
        case sf::Keyboard::Key::Escape:
          window.close();
          break;
        case sf::Keyboard::Key::Num1:
          app.scene = SceneId::Room;
          needReset = true;
          break;
        case sf::Keyboard::Key::Num2:
          app.scene = SceneId::Tunnel;
          needReset = true;
          break;
        case sf::Keyboard::Key::Num3:
          app.scene = SceneId::MultiRate;
          needReset = true;
          break;
        case sf::Keyboard::Key::S:
          app.scene = SceneId::Stack;
          needReset = true;
          break;
        case sf::Keyboard::Key::D:
          app.mode = Mode::Discrete;
          needReset = true;
          break;
        case sf::Keyboard::Key::C:
          app.mode = Mode::CCD;
          needReset = true;
          break;
        case sf::Keyboard::Key::M:
          app.mode = Mode::MultiRate;
          needReset = true;
          break;
        case sf::Keyboard::Key::Num4:
          app.hz = cfg::HzKey4;
          needReset = true;
          break;
        case sf::Keyboard::Key::Num5:
          app.hz = cfg::HzKey5;
          needReset = true;
          break;
        case sf::Keyboard::Key::Num6:
          app.hz = cfg::HzKey6;
          needReset = true;
          break;
        case sf::Keyboard::Key::R:
          needReset = true;
          break;
        case sf::Keyboard::Key::P:
          app.paused = !app.paused;
          break;
        case sf::Keyboard::Key::N:
          if (app.paused) app.stepOnce = true;
          break;
        case sf::Keyboard::Key::I:
          app.interp = !app.interp;
          break;
        case sf::Keyboard::Key::T:
          expState = 1;
          break;
        default:
          break;
      }
      if (needReset) app.reset();
    }

    const auto now = Clock::now();
    double frameTime = std::chrono::duration<double>(now - last).count();
    last = now;
    app.hud.elapsed += frameTime;
    frameTime = std::min(frameTime, cfg::MaxFrameTime);

    const double dt = 1.0 / app.hz;
    long stepsThisFrame = 0;
    StepStats stats;
    const auto p0 = Clock::now();
    if (expState == 0) {
      if (!app.paused) {
        app.acc += frameTime;
        while (app.acc >= dt) {
          stepWorld(app.world, app.mode, dt, &stats);
          app.acc -= dt;
          ++stepsThisFrame;
        }
      } else if (app.stepOnce) {
        stepWorld(app.world, app.mode, dt, &stats);
        ++stepsThisFrame;
      }
    }
    app.stepOnce = false;
    const auto p1 = Clock::now();
    app.hud.physSec += std::chrono::duration<double>(p1 - p0).count();
    app.hud.steps += stepsThisFrame;
    app.hud.contacts += stats.ccdContacts;
    ++app.hud.frames;

    if (app.hud.elapsed >= cfg::HudAverageTime) {
      HudStats& h = app.hud;
      h.msFrame = h.physSec * 1000.0 / h.frames;
      h.stepsFrame = double(h.steps) / h.frames;
      h.fastFrame = h.stepsFrame * cfg::FastSubsteps;
      h.contactsStep = h.steps ? double(h.contacts) / h.steps : 0.0;
      h.fps = h.frames / h.elapsed;
      std::printf(
          "[%s | %s | %d Hz] ms/frame %.3f | steps/frame %.2f | fast "
          "steps/frame %.2f | contacts/step %.1f | FPS %.0f | tunneled "
          "%d/%zu\n",
          sceneName(app.scene), modeName(app.mode), app.hz, h.msFrame,
          h.stepsFrame, app.mode == Mode::MultiRate ? h.fastFrame : 0.0,
          h.contactsStep, h.fps, app.world.tunneledCount(),
          app.world.fast.size());
      h.resetAccum();
    }

    const double alpha = app.paused ? 1.0 : std::clamp(app.acc / dt, 0.0, 1.0);

    window.clear(sf::Color(34, 20, 48));
    for (const Wall& w : app.world.walls) {
      rect.setSize({float(w.x1 - w.x0), float(w.y1 - w.y0)});
      rect.setPosition({float(w.x0), float(w.y0)});
      rect.setFillColor(w.isTunnel ? sf::Color(255, 170, 60)
                                   : sf::Color(120, 85, 150));
      window.draw(rect);
    }
    window.draw(border);

    auto drawBody = [&](const Body& b, sf::Color col) {
      const Vec2 p = drawPos(b, alpha, app.interp);
      circle.setRadius(float(b.r));
      circle.setOrigin({float(b.r), float(b.r)});
      circle.setPosition({float(p.x), float(p.y)});
      circle.setFillColor(col);
      window.draw(circle);
    };
    for (const Body& b : app.world.statics)
      drawBody(b, sf::Color(180, 130, 100));
    for (const Body& b : app.world.slow)
      drawBody(b,
               b.tunneled ? sf::Color(255, 255, 255) : sf::Color(90, 215, 140));
    for (const Body& b : app.world.fast)
      drawBody(b,
               b.tunneled ? sf::Color(255, 255, 255) : sf::Color(255, 90, 200));

    if (hudText_) {
      hudText_->setString(
          expState ? std::string("Running experiments... see the console "
                                 "(results: experiments.txt)")
                   : hudText(app));
      window.draw(*hudText_);
      window.draw(*helpText_);
    }
    window.display();

    if (expState == 1)
      expState = 2;
    else if (expState == 2) {
      runAllExperiments("experiments.txt");
      expState = 0;
      last = Clock::now();
      app.hud.resetAccum();
    }
  }
  return 0;
}
