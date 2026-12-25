# STM32 FreeRTOS Labyrinth

A tilt-controlled maze game for the STM32F429I Discovery board, written in C on FreeRTOS. Tilt the board to roll the ball through a randomly generated maze, reach the waypoints in order, and avoid the holes before time runs out. Holding the USER button spends stored energy to pass through walls and over holes.

## Design

| Task | Rate | Priority | Job |
|---|---|---|---|
| `GameTask` | 50 Hz | Normal | Gyro sampling, physics, collisions, game state |
| `LcdTask` | ~30 Hz | Low | Snapshots the game state and draws the frame |
| `LedTask` | 1 kHz | Low | Energy level (green, pulse-density modulated) and recharge warning (red) |

- The tasks share one game-state struct protected by a mutex. `LcdTask` copies what it needs and releases the mutex before drawing.
- `GameTask` calibrates gyro bias at startup, integrates tilt, and moves the ball in substeps of at most 1 mm so it can't skip through walls.
- Mazes are generated with a randomized depth-first search using an explicit stack.
- The USER button is read through an EXTI interrupt.

## Timing

Captured with SEGGER SystemView: `LcdTask` uses about 74% of the CPU, `LedTask` 3%, `GameTask` under 1%, and the system is idle about 22% of the time.

![SystemView trace](docs/systemview_overview.png)

## Layout

- `firmware/Core/Src/GameTask.c`, `LcdTask.c`, `LedTask.c`: game, rendering and LED tasks
- `firmware/Core/Inc/GameConfig.h`: game settings
- `docs/`: task diagram and SystemView traces

Import `firmware/` into STM32CubeIDE to build.

## Credits

The game, rendering and LED tasks are my work. The project started from a provided STM32CubeIDE template, and the LCD and gyro drivers are adapted from code by the authors named in those files. STM32 HAL, CMSIS, FreeRTOS and SEGGER SystemView belong to their respective owners and keep their original licenses.
