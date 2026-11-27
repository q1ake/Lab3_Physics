# PZ3_Physics: 2D rigid body, CCD и multi-rate (C++17, SFML 3)

Практическая работа №3 «Механика». Круги + прямоугольные стенки (AABB).
Три режима шага физики: **Discrete**, **CCD**, **Multi-rate** (60 Гц + быстрые тела на 240 Гц).

## Что нужно для сборки
- Windows, Visual Studio 2022 (рабочая нагрузка «Разработка классических приложений на C++»,
  в ней должны быть «Инструменты CMake для Windows»; версия VS не ниже 17.10, нужен CMake >= 3.28)
- Git (CMake сам скачает SFML 3.0.2 с GitHub, интернет нужен при первой сборке)

## Сборка в Visual Studio 2022
1. Файл -> Открыть -> **Папка...** -> выбрать папку проекта (где лежит CMakeLists.txt).
2. Сверху выбрать конфигурацию **x64 Release**, дождаться «CMake generation finished».
3. Сборка -> Собрать все, затем запуск `PZ3_Physics.exe` (выбор цели рядом с зелёной стрелкой).

## Сборка из командной строки (x64 Native Tools Command Prompt for VS 2022)
```
cmake --preset x64-release
cmake --build out/build/x64-release
out\build\x64-release\PZ3_Physics.exe
```

## Клавиши
| Клавиша | Действие |
|---|---|
| 1 / 2 / 3 / S | сцена: Room / Tunnel / Multi-rate / Stack |
| D / C / M | режим: Discrete / CCD / Multi-rate |
| 4 / 5 / 6 | частота физики 60 / 120 / 240 Гц |
| P / N | пауза / один шаг на паузе |
| I | интерполяция вкл/выкл |
| R | перезапуск сцены |
| T | эксперименты без отрисовки (результат в консоль и в experiments.txt) |
| Esc | выход |

Смена сцены, режима или частоты перезапускает сцену. Эксперименты можно запустить и без окна:
`PZ3_Physics.exe --experiments`.

## Файлы
`Config.h` (все числа), `Vec2.h`, `Physics.*` (модель, интегрирование, дискретные столкновения, CCD, multi-rate),
`Scenes.*` (сцены), `Experiments.*` (эксперименты), `main.cpp` (окно, цикл, HUD).

