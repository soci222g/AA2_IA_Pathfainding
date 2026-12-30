#ifndef ENGINE_AGENT_HPP
#define ENGINE_AGENT_HPP
#include <vector>
#include "Vector2.hpp"

class CompositeBehavior; // forward declaration (Agent.cpp includes CompositeBehavior.h)

class World; // forward declaration (Agent.cpp includes World.hpp)
class Agent;

// AA4 tasca 1: un estat de la FSM es un punter a la funcio que l'executa cada frame.
using StateFn = void (*)(Agent&, float, const World&);

// AA4 tasca 2: les accions, les puntuacions i la inercia d'un agent amb Utility AI (UtilityAI.h).
namespace Utility { struct Brain; }

// AA4 tasca 2: un enemic que l'agent ha vist, i fa quants segons.
struct SeenEnemy
{
	int id;
	Vector2 position;
	float age;
};

// FILE: a moving agent - the thing students' AI actually drives.
// FITS IN: pure kinematics/AI, no SDL/rendering/isometric maths (Game draws it).
// EXTEND: Agent::update below is where steering happens - for now it always
// seeks the agent's own target; this is where your own behaviours
// (flee/arrive/wander/path-follow) go.

enum class Team
{
	NONE,
	RED,
	BLUE,
	THIEF // AA4 tasca 2: el lladre (enemic dels guardies)
};

class Agent
{
public:
	std::vector<Vector2> path; // The path the agent is following
	int pathIndex = -1; // The current index in the path (-1 = aun no incorporado, ver PathFollowingBehavior)
	Team team = Team::NONE; // The team the agent belongs to
    
    //Blue team
    bool isLeader = false;
    Vector2 destination; 
	bool reachedDestination = false;   
    float w = 0.0f; //weight
	float replanTimer = 0.0f; // Timer for replanning

    //Red Team
	std::vector<Vector2> patrolPoints; // The patrol points for the agent
	int pointIndex = 0; // The current index in the patrol points
    float influenceRadius = 0.0f;

    Vector2 position;                 // world-space position
    Vector2 velocity;                 // world-space velocity (units / second)
    // WATCH OUT: tuned relative to World::tileSize (currently 64 units/tile).
    // Keep these proportional to tileSize so behaviour (tiles/second, tiles
    // of radius) stays the same if the tile size ever changes again.
    float   maxSpeed = 400.0f;        // maximum speed (units / second)
    float   maxForce = 2800.0f;       // maximum steering acceleration (units / second^2)
    float   radius   = 16.0f;         // body radius, for later collision / arrival
    float   heading  = 0.0f;          // facing angle in radians (derived from velocity)

    // Current steering target in world-space, and whether one is set. Each
    // agent's own - not shared - so e.g. Game can point different agents at
    // different tiles (see Game::updateMouseTarget, which sets the selected
    // agent's target on click).
    Vector2 target;
    bool    hasTarget = false;
    
	CompositeBehavior* behavior = nullptr; // pointer to the agent's steering behavior

    // --- AA4 tasca 1: maquina d'estats, vida i cops ------------------------
    // nullptr = agent sense FSM (blaus i patrulles de l'AA3): es comporta com sempre.
    // Els estats i les transicions son a GuardFSM.
    StateFn state = nullptr;
    float   stateTime = 0.0f;         // segons que porta en l'estat actual

    int     id = -1;                  // unic; l'assigna World::ensureAgentIds
    float   maxHealth = 100.0f;
    float   health    = 100.0f;       // 0 = mort: ja no es mou ni pega
    bool    isAlive() const { return health > 0.0f; }
    bool    isPresent() const { return isAlive() && !escaped; }   // si no, no se'l pot veure ni atacar

    // Cop com a esdeveniment: l'atacant nomes escriu a hitTargetId (seu) i la victima,
    // en el seu propi update, el llegeix i es resta la vida ella mateixa.
    // Dura exactament un frame: es posa en un update i s'esborra al comencar el seguent.
    int     hitTargetId = -1;         // a qui he pegat aquest frame (-1 = a ningu)
    int     pendingHitId = -1;        // cop demanat pel jugador; update el passa a hitTargetId
    float   attackDamage = 20.0f;     // vida que treu cada cop
    float   attackCooldown = 0.0f;    // segons que falten per poder tornar a pegar

    // Memoria dels guardies (nomes la fa servir GuardFSM).
    int     targetId = -1;            // enemic que persegueix o ataca
    Vector2 lastKnownPos;             // on ha vist (o li han dit que hi ha) un enemic
    bool    alerting = false;         // "tinc un enemic a la vista": els companys ho llegeixen
    float   lostTimer = 0.0f;         // segons sense veure l'objectiu
    float   waitTimer = 0.0f;         // segons aturat al punt (vigilant o curant-se)
    float   repathTimer = 0.0f;       // segons fins al proxim A*
    float   deafTimer = 0.0f;         // segons que ignora avisos (si no podia arribar-hi)
    float   walkSpeed = 200.0f;       // velocitat de patrulla (maxSpeed canvia amb l'estat)
    Vector2 basePosition;             // on es retira a curar-se

    // --- AA4 tasca 2: Utility AI --------------------------------------------
    // nullptr = agent sense Utility AI: es comporta com sempre. El Brain es de nomes lectura i
    // el poden compartir uns quants agents; tot el que canvia es aqui, i nomes ho escriu l'agent.
    const Utility::Brain* brain = nullptr;
    int     action = -1;              // accio actual (index a Brain::actions)
    bool    committed = false;        // false = l'accio s'ha acabat: es pot triar sense inercia
    float   actionTime = 0.0f;        // segons que porta en l'accio actual
    float   decideTimer = 0.0f;       // segons fins a la proxima decisio
    int     discardedAction = -1;     // accio que ha fallat: puntua 0 fins que passa discardTimer
    float   discardTimer = 0.0f;
    std::vector<float> scores;        // ultima puntuacio de cada accio, sense la inercia

    // Memoria del lladre (nomes la fa servir ThiefAI).
    float   danger = 0.0f;            // perill de 0 a 1; baixa a poc a poc quan no veu ningu
    std::vector<SeenEnemy> seenEnemies;
    int     goalPoi = -1;             // punt d'interes on va (index a World::pois)
    int     carriedPoi = -1;          // tresor que porta (-1 = cap)
    std::vector<int> deliveredPois;   // tresors que ja ha tret per la sortida
    bool    escaped = false;          // ha marxat del mapa amb la feina feta

    // Summary: advance the agent by dt seconds (the per-frame AI tick).
    // Inputs: dt = seconds since last call; world = read-only tile grid/obstacles.
    // Side effects: mutates position/velocity/heading in place. Errors: none -
    // an agent with no target just holds still.
    // EXTEND: always seeks the target for now (see seek() below); this is
    // where your steering and decision-making (FSM, decision tree) code goes.
    Agent();
    void update(float dt, const World &world);

    // --- Influence map (per-agent scalar field over the tile grid) --------
    // Summary: a per-agent per-tile float layer for AI code to read/write:
    // influence, a cost field, a visited-heatmap, whatever an exercise needs.
    // IMPORTANT INVARIANT: call initInfluence() once (sized to World's tile
    // grid) before set/at - skip it and the map silently stays 0x0, so
    // setInfluence/influenceAt just no-op/return 0 instead of crashing.
    // EXTEND: add more layers the same way (another vector + width/height)
    // if an exercise needs, say, a cost field alongside a visited-heatmap.
    void  initInfluence(const World &world);
    void  setInfluence(int tileX, int tileY, float value);
    float influenceAt(int tileX, int tileY) const;   // 0 if out of bounds or uninitialised
    void  clearInfluence();

private:
    // Summary: Reynolds "seek" - steering force toward moving at full speed
    // straight at seekTarget. Output: a force (acceleration); no side effects.
    // Errors: none (normalized() below handles seekTarget == position safely).
    // EXTEND: the only steering behaviour provided - add flee/arrive/wander
    // alongside it (or replace it).
    Vector2 seek(const Vector2 &seekTarget) const;

    int                influenceWidth_  = 0;
    int                influenceHeight_ = 0;
    std::vector<float> influence_;
};

#endif // ENGINE_AGENT_HPP
