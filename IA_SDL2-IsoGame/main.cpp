/*
 * FILE: scene setup - build a World, place agents, run. This is the file
 * students edit to set up their own scene; engine machinery lives in engine/.
 * FITS IN: main() below is the whole program entry point.
 * EXTEND: add/position agents in the loop below, or give one custom
 * behaviour by editing Agent::update (engine/Agent.cpp).
 */
#include "core/initclose.hpp"
#include "core/logger.hpp"
#include "engine/Game.hpp"
#include "CompositeBehavior.h"
#include "SeparationBehavior.h"
#include "ArriveBehaviour.h"
#include "CohesionBehaviour.h"
#include "AlignmentBehavior.h"
#include "ObstacleBehavior.h"
#include "PathfindingBenchmark.h"
#include "TspBenchmark.h"
#include "UTrapDemo.h"
#include "TacticalDemo.h"
#include "FsmDemo.h"
#include "UtilityDemo.h"
#include "ThiefAI.h"
#include "RedTeam.h"
#include "ArmyBehaviors.h"
#include "AStar.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

// 128: pixel width of a ground tile's iso diamond on screen (halved
// internally to a 64-unit world tile - see Game::init's WATCH OUT comment).
// Purely visual; change freely, nothing AI-side depends on the exact number.
#define TILE_SIZE 128

namespace {

// DEMO ONLY — shows off the influence-map overlay (F1); it isn't a real AI
// signal: paints a radial gradient into `agent`'s own influence map, centred
// on (centerX, centerY) - max (+1) there, fading smoothly out to min (-1) at
// the map's far corners, like a source of influence radiating out and
// decaying with distance (the classic textbook picture of what this overlay
// is for). Influence maps are per-agent (Agent::setInfluence), so each agent
// can show a different picture; press F1 to see it, and (with more than one
// agent) Left/Right to cycle whose map is drawn. Replace this with values
// computed by your own AI code.
void paintDemoInfluence(World &world, Agent &agent, int centerX, int centerY)
{
    agent.initInfluence(world);
    int mapW = world.widthTiles;
    int mapH = world.heightTiles;
    float maxDist = 0.0f;
    for (int cx : { 0, mapW - 1 }) {
        for (int cy : { 0, mapH - 1 }) {
            float dx = (float)(cx - centerX);
            float dy = (float)(cy - centerY);
            maxDist = std::max(maxDist, std::sqrt(dx * dx + dy * dy));
        }
    }
    for (int y = 0; y < mapH; ++y) {
        for (int x = 0; x < mapW; ++x) {
            float dx = (float)(x - centerX);
            float dy = (float)(y - centerY);
            float t = std::min(std::sqrt(dx * dx + dy * dy) / maxDist, 1.0f);   // 0 at centre, 1 at the far corners
            agent.setInfluence(x, y, 1.0f - 2.0f * t);                          // +1 at centre -> -1 at the edges
        }
    }
}

// Nudges (tileX, tileY) to the nearest walkable tile if it's blocked (e.g. a
// demo spawn point that happens to land on a tree) - searches outward ring
// by ring so it finds the closest opening rather than a fixed direction.
void nudgeOffBlockedTile(const World &world, int &tileX, int &tileY)
{
    if (world.isWalkable(tileX, tileY)) {
        return;
    }
    int maxRadius = std::max(world.widthTiles, world.heightTiles);
    for (int radius = 1; radius <= maxRadius; ++radius) {
        for (int dy = -radius; dy <= radius; ++dy) {
            for (int dx = -radius; dx <= radius; ++dx) {
                if (std::max(std::abs(dx), std::abs(dy)) != radius) {
                    continue;   // only the outer ring at this radius
                }
                if (world.isWalkable(tileX + dx, tileY + dy)) {
                    tileX += dx;
                    tileY += dy;
                    return;
                }
            }
        }
    }
}

// True if the program was started with --windowed (or -w): boot into a
// 1360x768 window instead of borderless fullscreen. This is the fallback for
// a machine whose graphics driver or display setup misbehaves fullscreen -
// F11 toggles the same thing while running.
// Valor que sigue a `flag` en la linea de comandos (p. ej. --map aa3_maze), o nullptr.
const char *argValue(int argc, char *argv[], const char *flag)
{
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::strcmp(argv[i], flag) == 0) {
            return argv[i + 1];
        }
    }
    return nullptr;
}

bool hasFlag(int argc, char *argv[], const char *flag)
{
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], flag) == 0) {
            return true;
        }
    }
    return false;
}

bool wantsWindowed(int argc, char *argv[])
{
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--windowed") == 0 || std::strcmp(argv[i], "-w") == 0) {
            return true;
        }
    }
    return false;
}

// Checks that we're being run from the project folder, where data/ and logs/
// live. Launching the .exe from inside bin\Debug\ instead gives a game with
// no art and no map, which is confusing to debug from the symptoms alone, so
// say so plainly in the log and on the console instead.
void warnIfAssetsMissing(const std::string &mapPath)
{
    FILE *f = fopen(mapPath.c_str(), "r");
    if (f != NULL) {
        fclose(f);
        return;
    }
    std::string msg = "ERROR: cannot find '" + mapPath + "' from the current working directory. "
                      "Run the game from the project folder (the one holding data/ and logs/), "
                      "not from bin/Debug. In Visual Studio this is the Debugging > Working "
                      "Directory setting, already set to the project folder in IsoGame.vcxproj.";
    Logger::Instance()->writeToLog(msg, "runlog.txt");
    fprintf(stderr, "%s\n", msg.c_str());
}

} // namespace

int main(int argc, char *argv[])
{
    // AA3 punto 1: `IsoGame.exe --benchmark` compara BFS/Dijkstra/Greedy/A* en los 3 mapas
    // sin abrir ventana y escribe benchmark_results.md / benchmark_results.csv.
    if (hasFlag(argc, argv, "--benchmark")) {
        return runAllPathfindingBenchmarks("benchmark_results.md", "benchmark_results.csv") ? 0 : 1;
    }
    // AA3 punto 2: `IsoGame.exe --tsp-benchmark` mide fuerza bruta vs vecino mas cercano (+2-opt)
    // segun el numero de banderas K y escribe tsp_results.md / tsp_results.csv.
    if (hasFlag(argc, argv, "--tsp-benchmark")) {
        return runTspBenchmark("tsp_results.md", "tsp_results.csv") ? 0 : 1;
    }
    // AA3 punto 3: `IsoGame.exe --utrap-demo` simula el ejercito en aa3_utrap.map con el
    // flocking del AA1 (Arrive) y con PathFollowing, y escribe utrap_results.md / .csv.
    if (hasFlag(argc, argv, "--utrap-demo")) {
        return runUTrapDemo("utrap_results.md", "utrap_results.csv") ? 0 : 1;
    }
    // AA3 punto 4: `IsoGame.exe --tactic-demo` simula aa3_tactic.map con distintos w y con/sin
    // replanificacion dinamica, y escribe tactic_results.md / tactic_results.csv.
    if (hasFlag(argc, argv, "--tactic-demo")) {
        return runTacticalDemo("tactic_results.md", "tactic_results.csv") ? 0 : 1;
    }
    // AA4 tarea 1: `IsoGame.exe --fsm-demo` comprueba sin ventana la maquina de estados de los
    // guardias (todas las transiciones) y escribe fsm_results.md / fsm_results.csv.
    if (hasFlag(argc, argv, "--fsm-demo")) {
        return runFsmDemo("fsm_results.md", "fsm_results.csv") ? 0 : 1;
    }
    // AA4 tarea 2: `IsoGame.exe --utility-demo` comprueba sin ventana la Utility AI del ladron
    // (curvas, inercia, decisiones y el mapa aa4_thief) y escribe utility_results.md / .csv.
    if (hasFlag(argc, argv, "--utility-demo")) {
        return runUtilityDemo("utility_results.md", "utility_results.csv") ? 0 : 1;
    }

    Logger::Instance()->setLoggerDirectory("logs");
    Logger::Instance()->deleteLog("runlog.txt");

    // Mapa que se carga. Por defecto el de abajo; para cambiarlo sin recompilar:
    //   IsoGame.exe --map aa3_open | aa3_maze | aa3_utrap | aa3_flags (banderas, teclas T/Y) | aa3_tactic (equipo rojo, punto 4)
    //                 | aa4_guards (guardias con maquina de estados, AA4 tarea 1) | aa4_thief (ladron con Utility AI, AA4 tarea 2)
    // (o cambia kDefaultMap).
    const char* kDefaultMap = "data/maps/aa4_thief.map";
    std::string mapPathStr = kDefaultMap;
    if (const char *mapName = argValue(argc, argv, "--map")) {
        mapPathStr = std::string("data/maps/") + mapName + ".map";
    }
    const char *kMapPath = mapPathStr.c_str();
    warnIfAssetsMissing(kMapPath);

    initSDL((char *)"IsoEngine - AI Sandbox", !wantsWindowed(argc, argv));

    // Build the runtime from a data-driven map (size + trees/blocks) ...
    Game game(kMapPath, TILE_SIZE);

    // 1. Creem el comportament principal (Llista de Prioritats)
    //CompositeBehavior* mainBehavior = new CompositeBehavior(CompositeBehavior::Mode::PrioritizedList);

    // 2. L'evitació d'obstacles és la prioritat absoluta (es posa primer a la llista)

    // 3. Creem el sub-grup de flocking (Barreja per Pesos)
    // AA3 punto 3: dos compuestos con el mismo flocking (Obstacle 5, Separation 2,
    // Alignment 1, Cohesion 1). army.aa1 termina en Arrive (como en el AA1) y army.aa3
    // en PathFollowing (sigue el camino de A*). La tecla F cambia entre ellos en ejecucion.
    // Ver ArmyBehaviors.cpp.
    ArmyBehaviors army = createArmyBehaviors(new AStarPathfinding());
    CompositeBehavior* flocking = army.aa3;

    // mainBehavior->Add(flocking, 1.0f);
    
    // ... place a few agents near the middle of the map, close enough
    // together to demo Left/Right agent-cycling at a glance - Click sets
    // the *selected* agent's target (Left/Right picks which one, Click
    // moves it), and each gets its own personalised influence map, centred
    // on its own spawn tile, so F1 visibly shows a different overlay
    // per agent too.
    // EXTEND: add/move agents here - push_back as many as you like, give
    // each a distinct position.x/y (world units - see World::tileCenter),
    // and optionally its own maxSpeed/radius/influence map.
    int centerX = game.world().widthTiles / 2;
    int centerY = game.world().heightTiles / 2;
    const int spawnOffsets[20][2] = { { -8, -8 },{ -4, -8 },{ 0, -8 },{ 4, -8 },{ 8, -8 },
        { -8, -4 },{ -4, -4 },{ 0, -4 },{ 4, -4 },{ 8, -4 },
        { -8,  0 },{ -4,  0 },{ 0,  0 },{ 4,  0 },{ 8,  0 },
        { -8,  4 },{ -4,  4 },{ 0,  4 },{ 4,  4 },{ 8,  4 } };
    // Rutas del equipo rojo (se crean mas abajo). Si hay guardias (AA4), el ejercito azul es
    // una escuadra de 5 junta en el centro, para que se lea bien quien ve a quien. Si hay un
    // ladron (AA4 tarea 2) no hay ejercito azul, y el ladron es el primer agente.
    std::vector<RedTeam::Route> redRoutes;
    RedTeam::loadPatrols(RedTeam::patrolsPathFor(mapPathStr), redRoutes);
    const bool hasGuards = std::any_of(redRoutes.begin(), redRoutes.end(),
                                       [](const RedTeam::Route &r) { return r.guard; });
    const int squadOffsets[5][2] = { { 0, 0 }, { -1, -1 }, { 1, -1 }, { -1, 1 }, { 1, 1 } };
    const ThiefAI::Escena scene = ThiefAI::llegeixEscena(RedTeam::patrolsPathFor(mapPathStr));
    const int armySize = !scene.lladres.empty() ? 0 : hasGuards ? 5 : 20;
    for (int i = 0; i < armySize; ++i) {
        const int *offset = hasGuards ? squadOffsets[i] : spawnOffsets[i];
        int tileX = centerX + offset[0];
        int tileY = centerY + offset[1];
        nudgeOffBlockedTile(game.world(), tileX, tileY);
        Agent agent;
        agent.position = game.world().tileCenter(tileX, tileY);
        paintDemoInfluence(game.world(), agent, tileX, tileY);
		agent.behavior = flocking; // assign the composite behavior to the agent
        game.world().agents.push_back(agent);
    }
    // Los agentes creados forman el ejercito azul; el primero es el lider (calcula el camino).
    // (Antes el bucle escribia siempre en agents[0].team y el resto quedaba sin equipo.)
    // El equipo rojo, que patrulla, se anadira en el punto 4.
    for (Agent &a : game.world().agents) {
        a.team = Team::BLUE;
    }
    if (!game.world().agents.empty()) {
        game.world().agents[0].isLeader = true;
    }
    game.setArmyBehaviors(army);
    ThiefAI::crea(game.world(), scene);

    // AA3 punto 4: equipo rojo. Si junto al mapa hay un archivo .patrols (p. ej.
    // data/maps/aa3_tactic.patrols), se crea un soldado rojo por ruta, que patrulla con
    // Obstacle + Separation + PatrolBehavior. Mapas sin .patrols: sin rojos (como antes).
    if (!redRoutes.empty()) {
        RedTeam::spawn(game.world(), redRoutes, RedTeam::createRedBehavior());
        Logger::Instance()->writeToLog("Equipo rojo: " + std::to_string(redRoutes.size()) + " soldados patrullando",
                                       "runlog.txt");
    }
    if (!game.world().agents.empty()) {
        game.centerCameraOn(game.world().agents[0].position);
    }

    // ... and run. Move the mouse; the agents seek the tile under it,
    // and the trees/blocks from the map file are placed as obstacles.
    game.run();

    closeDownSDL();
    return 0;
}
