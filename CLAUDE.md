# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

University AI assignment (AA3, pathfinding) in C++17 on top of a teaching framework: an isometric SDL2 sandbox. All code is in `IA_SDL2-IsoGame/`; paths below are relative to it. The framework code (`engine/`, `core/`, `iso/`) came with the course. The assignment code is mostly the `.h`/`.cpp` files in the project root, plus additions to `main.cpp`, `engine/Game.*` and `engine/Agent.hpp`.

`README.md` documents the original framework (map format, code map, troubleshooting) but not the assignment features or their keys.

The work is split into four parts, "punto 1-4" in comments and commits:
1. BFS / Dijkstra / Greedy / A* comparison
2. Visiting several flags (TSP)
3. Army path following combined with flocking
4. Tactical A* over enemy influence, with dynamic replanning

## Build and run

Build with MSBuild (x64 only; SDL2 is bundled in `external/SDL2`). In PowerShell, from `IA_SDL2-IsoGame/`:

```powershell
$msbuild = & "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe" -latest -prerelease -requires Microsoft.Component.MSBuild -find 'MSBuild\**\Bin\MSBuild.exe' | Select-Object -First 1
& $msbuild IsoGame.sln /m /v:minimal /p:Configuration=Release /p:Platform=x64
```

The output is `bin\<Configuration>\isogame.exe`. Conversion warnings (C4244, C4267) in `iso/`, `core/` and `engine/Game.cpp` are already there.

- **New `.cpp` files must be added to `IsoGame.vcxproj`** (and `.vcxproj.filters`).
- **`CMakeLists.txt` is out of date**: it lists none of the root-level sources, so the CMake build described in the README will not link until they are added.

Run from `IA_SDL2-IsoGame/`, not from `bin\`, because `data/` is resolved against the working directory:

```powershell
.\bin\Release\isogame.exe --windowed --map aa3_flags
```

`--map` takes a name from `data/maps/` without the extension. The default is `aa3_tactic` (`kDefaultMap` in `main.cpp`).

## Verifying changes

There is no unit test suite or linter. The headless modes serve as regression checks. They open no window, print Markdown tables, and write `.md` and `.csv` results to the working directory:

| Flag | Covers | Output |
|---|---|---|
| `--benchmark` | punto 1, on open/maze/utrap maps | `benchmark_results.*` |
| `--tsp-benchmark` | punto 2 (the slowest, about 20 s) | `tsp_results.*` |
| `--utrap-demo` | punto 3, AA1 Arrive vs AA3 PathFollowing | `utrap_results.*` |
| `--tactic-demo` | punto 4, several `w` values, with and without replanning | `tactic_results.*` |

The result files are not git-ignored. `runlog.txt` in `IA_SDL2-IsoGame/` is tracked, and the game appends to it when the `logs/` folder does not exist, so check `git status` before committing.

## Architecture

**Layers.** `World` and `Agent` hold plain 2D world-space data with no SDL. `Game` is the only class that knows both `World` and the isometric renderer. AI code must not use screen coordinates, and must stay free of SDL so the headless modes can use it.

**Frame order** (`Game::update`): camera, then `World::update` (every `Agent::update`, which calls `behavior->GetSteering`), then `ArmyController::update` (influence and replanning), then animations.

**Pathfinding.** `Pathfinding` is the abstract base. `findPath` takes and returns world-space positions, and returns a `PathResult` that also carries cost, explored nodes, time in ms and exploration order. The base class provides:
- `neighbours()`: 8-connected, and forbids cutting corners, to match the collision check in `Agent.cpp` (`canOccupy`)
- `heuristic()`: octile
- `extraTileCost()`: a virtual hook added to each step, in both `neighbours()` and `reconstructPath()`

`TacticalAStarPathfinding` is `AStarPathfinding` with only `extraTileCost` overridden (`w * influence`). Extra costs must stay non-negative or the heuristic stops being admissible.

**Steering.** `SteeringBehavior` is the interface, and `CompositeBehavior` combines children by weighted blending or as a prioritized list. `createArmyBehaviors()` builds the two army composites, `aa1` (flocking + Arrive) and `aa3` (the same flocking + PathFollowing). Behaviour objects are shared by all agents, so per-agent state belongs in `Agent` (`path`, `pathIndex`, `pointIndex`), not in the behaviour.

**Army flow.** On a click, `Game::computeArmyPath` calls `ArmyController::setGoal`. The blue leader plans one path, and `PathFollowingBehavior::assignPath` copies it to every blue agent with `pathIndex = -1`, meaning "not joined yet". Each agent then joins the path at a nearby visible waypoint, or uses its fallback A* if it sees none.
- With `w = 0` the army uses the algorithm chosen with keys 1-4. With `w > 0` (default 5) it always uses tactical A*.
- `ArmyController` repaints enemy influence into the **leader's** influence map every frame. It replans on Goal, Danger, Blocked or Timer, and the last three only replace the plan if the new one is at least `minImprovement` cheaper.
- Flag tours use `followFixedPath`, which disables replanning so that no flag is skipped.

**Red team.** `RedTeam` reads patrol routes from `data/maps/<map>.patrols` (format in `RedTeam.h`). A map without that file has no enemies.

## Gotchas

- `Game` halves its tile size: `TILE_SIZE` is 128 but `World::tileSize` is 64. Speeds, radii and forces are in world units and tuned for 64.
- `World::addObject` blocks its tile. Flags are `tile 0 x y` objects, and `FlagTour::collectFlags` must run to unblock them, or they are unreachable.
- `World::agents` is a `std::vector<Agent>` by value. Do not keep an `Agent*` across a `push_back`.
- The blue army spawn grid is duplicated in `main.cpp` and `spawnBlueArmy()` (`ArmyBehaviors.cpp`, used by the headless demos). Keep them in sync.
- The influence map has two uses: with enemies present the leader's is overwritten every frame, while a click also paints the exploration order into the selected agent's map.

## Assignment keys

These are handled in `Game::processInput`; the README lists the framework keys.

| Key | Action |
|---|---|
| Click | Send the whole blue army, and run the active algorithm for the selected agent |
| `1`-`4`, `P` | Choose BFS / Dijkstra / Greedy / A*, or cycle through them |
| `T` / `Y` | Compute the flag tour: optimal (brute force) / approximate (nearest neighbour + 2-opt) |
| `R` | Army follows the computed flag tour |
| `F` | Switch the army between AA1 (Arrive) and AA3 (PathFollowing) |
| `N` / `M` | Lower / raise `w` |
| `E` | Toggle dynamic replanning |
| `F1` or `I` | Debug overlay, needed to see paths, influence and exploration |

## Conventions

- Comments and logs in the assignment code are in Spanish or Catalan, and framework comments are in English. Match the surrounding file.
- Assignment headers are `.h` with `#pragma once`; framework headers are `.hpp` with include guards. Indentation is mixed (mostly tabs in assignment files, 4 spaces in the framework), so follow the file you are editing.
- Work happens on `feature/*` branches merged into `develop`; `main` is the default branch.
