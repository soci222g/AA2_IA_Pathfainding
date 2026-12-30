#ifndef ENGINE_GAME_HPP
#define ENGINE_GAME_HPP
#include <vector>
#include <string>
#include <map>
#include <memory>
#include "World.hpp"
#include "../Pathfinding.h"
#include "../FlagTour.h"
#include "../ArmyBehaviors.h"
#include "../ArmyController.h"
#include "Animation.hpp"
#include "../core/texture_pool.hpp"
#include "../iso/isoEngine.hpp"

// FILE: the runtime - owns the isometric engine, texture pool and World; runs
// input -> update -> render. Only place that knows both the AI-facing World
// and the isometric renderer (worldToScreen/screenToWorld convert between them).
// EXTEND: processInput()/update() is where new input-driven test controls go
// (see cycleWeapon/triggerAttack/cycleSelectedAgent for the existing pattern).
//
// Typical usage:
//     Game game(64, 64, 64);
//     Agent a; a.position = game.world().tileCenter(32, 32);
//     game.world().agents.push_back(a);
//     game.run();

// EXTEND: new weapon variant - add it here, then to weaponSuffix() in
// Game.cpp (maps it to the sprite pack's filename suffix). Nothing else
// needs touching: ensureWeaponTextures() loads a weapon's sheets the first
// time one is actually used. Purely cosmetic (selects which sheets Animator
// plays) - a student's FSM/decision-maker eventually drives this instead
// of a key (see cycleWeapon below).
enum class Weapon { Unarmed, Sword, Bow };

class Game
{
public:
    // Summary: build an empty map (no file) of the given size, in tiles.
    // Output: a ready-to-run Game; typically push_back agents next.
    Game(int mapWidthTiles, int mapHeightTiles, int tileSize);
    // Summary: load size + tree/block/wall objects from a .map file (format
    // in MapLoader.hpp). Errors: a missing/malformed file logs a warning and
    // falls back to a 64x64 empty map - it does not throw or abort.
    Game(const std::string &mapPath, int tileSize);
    ~Game();

    World &world() { return world_; }
    // Summary: the main loop - processInput/update/render every frame until
    // Esc or window-close. Blocks until then; call this last.
    void run();

    // Scroll the camera so the given world-space point is centred on screen.
    // Typically called once after placing the initial agent(s).
    void centerCameraOn(const Vector2 &worldPos);

    // AA3 punto 3: los dos compuestos del ejercito azul (AA1 con Arrive, AA3 con
    // PathFollowing). Se llama una vez desde main.cpp; el ejercito empieza en AA3.
    void setArmyBehaviors(const ArmyBehaviors &army);

private:
    void init(int mapWidthTiles, int mapHeightTiles, int tileSize);
    // EXTEND: new keybindings/test controls go in here (see the else-if
    // chain in Game.cpp, and cycleWeapon/triggerAttack for the pattern).
    void processInput();
    void update(float dt);
    // EXTEND: draw order here is back-to-front by depth; F1/I debug drawing
    // (targets, influence map, markers) is appended at the end - see Game.cpp.
    void render();
    void drawGround();
    void drawAgent(size_t index);
    void drawObject(size_t index);

    // Convert a world-space position to a screen-space point (isometric).
    void worldToScreen(const Vector2 &world, int &screenX, int &screenY) const;
    // Inverse of worldToScreen: the world-space point currently under a given
    // screen pixel.
    Vector2 screenToWorld(int screenX, int screenY) const;
    // The world-space point currently at the centre of the screen.
    Vector2 screenCenterWorldPos() const;
    // Set the selected agent's target to the tile under the mouse.
    void updateMouseTarget();
    // Keep WASD/edge-scroll from panning the map entirely off-screen.
    void clampCameraToMap();
    // Pure version of the maths isoEngineCenterMap uses internally: what
    // mapScroll2Dpos would centre this world point, without touching iso_.
    point2DT mapScrollForCenterOn(const Vector2 &worldPos) const;

    // Animation: keep one Animator + facing per agent, in step with world_.agents.
    // IMPORTANT INVARIANT: animators_/facing_/weapons_/attacking_ below are
    // index-aligned with world_.agents - call ensureAgentVisuals() before
    // indexing any of them with an agent index, or a newly-added agent has
    // no matching entry yet (out-of-bounds). update()/render() already do this.
    void     ensureAgentVisuals();
    Animator makeCharacterAnimator(Weapon weapon);
    void     updateAnimations(float dt);
    // Summary: load one weapon's sprite sheets into the texture pool, once.
    // Called by makeCharacterAnimator, so switching weapon (Tab) or adding an
    // agent pulls in whatever art it needs by itself.
    // WATCH OUT: loading every weapon up front was ~700 MB of GPU texture
    // memory before the first frame ever appeared - slow enough on a weak
    // integrated GPU to look like a hang, and an outright failure on a
    // machine short of memory. One weapon at a time is ~1/3 of that.
    void     ensureWeaponTextures(Weapon weapon);
    // Summary: draw a progress bar and pump the event queue mid-load, so the
    // window is visible and responsive (and Esc/Alt+F4 work) while the sprite
    // sheets stream in instead of showing a black "Not responding" window.
    // Inputs: what - short label for the log; progress - 0..1.
    void     showLoadingScreen(const std::string &what, float progress);

    // AA4 tasca 1: animacions que nomes cal carregar si passen (Run/Death/Hit). Carrega nomes el
    // full de la direccio `dir` el primer cop que es demana (carregar els 3 jocs sencers en
    // engegar ocuparia tant com tots els de l'arma) i l'afegeix a l'animator de l'agent.
    // Torna false si el full no existeix: qui la crida ha de fer servir una altra animacio.
    bool     ensureExtraAnimation(size_t index, const std::string &set, const std::string &name,
                                  int dir, float frameSeconds, bool loop);

    // --- Guardies amb maquina d'estats (AA4, tasca 1) -------------------------
    // Sempre visible (no cal F1): rombe amb el color de l'estat sobre el cap de cada guardia i
    // barres de vida. Cada canvi d'estat s'escriu al log i al titol; es detecta aqui comparant
    // amb l'estat del frame anterior, perque la FSM no sap res de finestres ni de logs.
    bool hasGuards() const;
    void reportStateChanges();
    void drawGuardOverlay();

    // --- Lladre amb Utility AI (AA4, tasca 2) ---------------------------------
    // Tambe sempre visible: els punts d'interes a terra i, sobre el lladre, el rombe amb el color
    // de l'accio, una barra per cada puntuacio (marcada la de l'accio actual) i el boti que porta.
    // La camera el segueix fins que es mou a ma; C hi torna.
    void reportActionChanges();
    void drawPointsOfInterest();
    void drawThiefScores(const Agent &thief, int sx, int bottomY);

    // TAB: cycle the selected agent's weapon (rebuilds its Animator against
    // the new weapon's sheets). SPACE: play a one-shot attack on the
    // selected agent (no-op while unarmed - there's no Attack_Unarmed
    // sheet). AA4: with guards on the map, SPACE also makes the selected blue
    // agent hit the nearest enemy in reach. Test-harness controls, standing in for what a student's
    // FSM/decision-maker will eventually trigger per-agent instead of a key.
    void cycleWeapon();
    void triggerAttack();

    // Left/Right arrows: cycle which agent is selected - Click sets that
    // agent's target, and (only visible while F1 debug mode is on, but the
    // selection itself works regardless) F1's overlay shows that agent's
    // influence map, with a marker on the selected agent. direction is +1
    // (next) or -1 (previous).
    void cycleSelectedAgent(int direction);

    // --- Pathfinding (AA3, punto 1) -------------------------------------------
    // Teclas 1..4 eligen el algoritmo (1 BFS, 2 Dijkstra, 3 Greedy, 4 A*) y P los
    // rota. Al hacer clic se calcula el camino del agente seleccionado hasta la
    // casilla clicada con el algoritmo activo; al cambiar de algoritmo se repite
    // la ultima consulta para poder compararlos con el mismo origen/destino.
    // El orden de exploracion se pinta en el mapa de influencia de ese agente
    // (visible con F1): mas tenue = explorado antes, mas intenso = despues.
    void selectAlgorithm(size_t index);
    void runPathfinding();
    void reportPathfinding();

    // --- Multiples objetivos / TSP (AA3, punto 2) -----------------------------
    // T: orden optimo (fuerza bruta). Y: orden aproximado (vecino mas cercano + 2-opt).
    // Recorrido: agente seleccionado -> todas las banderas -> ultima casilla clicada
    // (si no se ha clicado ninguna, vuelve al punto de partida). Se calculan los dos
    // metodos para poder comparar; se dibuja el elegido con F1 (lineas magenta y
    // numero de orden sobre cada bandera). Coste, tiempos y orden van al titulo y al log.
    void computeFlagTour(bool bruteForce);

    // --- Seguimiento de caminos con el ejercito (AA3, punto 3) ----------------
    // Al hacer clic, el lider azul calcula el camino con el algoritmo activo (1-4) y
    // se copia a todo el ejercito, que lo sigue con PathFollowing sin romper el flocking.
    // F: cambia entre el flocking del AA1 (Arrive, linea recta) y el del AA3 (PathFollowing).
    // R: el ejercito recorre la ruta de banderas calculada con T/Y.
    void computeArmyPath(const Vector2 &goal);
    void toggleArmyMode();
    void followFlagTour();
    Agent *armyLeader();

    // --- Pathfinding tactico y dinamico (AA3, punto 4) -----------------------
    // armyCtl_ pinta cada frame la influencia de los rojos en el mapa del lider y
    // replanifica con el A* tactico (coste = 1 + w * influencia) cuando el plan deja de
    // ser valido. N / M: bajar / subir w. E: activar / desactivar la replanificacion
    // dinamica. El titulo muestra w, los enemigos y las replanificaciones por motivo.
    void changeTacticalWeight(int direction);
    void toggleReplanning();
    void reportTactical(const char *event);

    TexturePool  texturePool_;
    isoEngineT  *iso_ = nullptr;
    World        world_;
    std::vector<Animator> animators_;    // one per agent (index-aligned)
    std::vector<int>      facing_;        // last facing per agent (0..15)
    std::vector<Weapon>   weapons_;       // current weapon per agent
    std::vector<bool>     attacking_;     // mid one-shot attack per agent
    std::vector<bool>     hurting_;       // AA4: mid one-shot Hit animation per agent
    std::vector<float>    lastHealth_;    // AA4: vida al frame anterior (per detectar els cops)
    std::vector<StateFn>  lastState_;     // AA4: estat al frame anterior (per al log)
    std::vector<int>      lastAction_;    // AA4: accio al frame anterior (per al log)
    std::map<std::string, bool> extraSheets_; // AA4: fulls Run/Death/Hit ja demanats -> si existeixen
    std::vector<Weapon>   loadedWeapons_; // whose sheets ensureWeaponTextures has loaded
    Texture     *treeTex_    = nullptr;
    Texture     *tilesetTex_  = nullptr;   // isotiles.png, for tile-set object sprites
    bool         running_ = true;
    bool         debugMode_ = false;   // F1: steering target/line + object tile markers
    bool         showGrid_  = false;   // G: code-drawn corner-dot tile grid
    bool         followThief_ = true;  // AA4: la camera segueix el lladre (C: hi torna)
    size_t       selectedAgentIndex_ = 0;   // Left/Right: which agent Click targets / F1 inspects

    std::vector<std::unique_ptr<Pathfinding>> algorithms_;   // BFS, Dijkstra, Greedy, A*
    std::vector<std::string>                  algorithmNames_;
    size_t                  algorithmIndex_ = 3;             // activo (A* por defecto)
    bool                    hasLastQuery_ = false;           // hay una consulta que repetir
    Vector2                 lastStart_;
    Vector2                 lastGoal_;
    Pathfinding::PathResult lastResult_;                     // ultimo resultado (se dibuja con F1)

    std::vector<FlagTour::Tile> flags_;      // banderas del mapa (casillas ya desbloqueadas)
    bool                    hasTour_ = false;
    std::vector<Vector2>    tourPath_;       // recorrido completo (tramos A* concatenados)
    std::vector<Vector2>    tourStops_;      // banderas en el orden de visita

    ArmyBehaviors           army_;                       // compuestos AA1 / AA3 (de main.cpp)
    bool                    armyPathFollowing_ = true;   // true = AA3 (PathFollowing)
    ArmyController          armyCtl_;                    // plan del ejercito (camino, influencia, replanificacion)
};

#endif // ENGINE_GAME_HPP
