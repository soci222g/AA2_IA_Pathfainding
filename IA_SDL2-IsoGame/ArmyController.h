#pragma once
#include "TacticalAStar.h"
#include "engine/Agent.hpp"
#include "engine/Vector2.hpp"
#include <vector>

class World;
class Pathfinding;

// AA3 punto 4: pathfinding tactico y dinamico del ejercito azul.
//
// Cada frame (update):
//   1. Mapa de influencia: el lider azul pinta en SU mapa de influencia la de cada
//      enemigo (equipo rojo): 1 en la casilla del enemigo y bajando linealmente hasta 0
//      a influenceRadius. Si dos enemigos se solapan se queda el maximo. Es el mapa de
//      todo el equipo: el A* tactico lo lee del lider.
//   2. Replanificacion: si el plan deja de ser valido, el lider vuelve a calcular el
//      camino con el A* tactico (coste = 1 + w * influencia) y se copia a todo el
//      ejercito (PathFollowingBehavior::assignPath). Disparadores:
//        - Goal    : el objetivo ha cambiado (clic).
//        - Danger  : un tramo proximo del camino tiene ahora mucha mas influencia que
//                    cuando se planifico (un enemigo se ha acercado al camino).
//        - Blocked : un enemigo esta encima de un tramo proximo del camino.
//        - Timer   : han pasado replanInterval segundos desde el ultimo plan.
//      Danger, Blocked y Timer solo actuan con w > 0 (con w = 0 el A* ignora la
//      influencia y el camino no cambiaria) y mientras el lider no ha llegado.
//      Entre dos replanificaciones pasa como minimo minReplanGap (evita oscilar), y un
//      disparador dinamico solo cambia el plan si el nuevo camino es al menos un
//      minImprovement mas barato que seguir con el actual (con la influencia de ahora).
//
// Con w = 0 el ejercito usa el algoritmo base (el activo con las teclas 1-4), es decir,
// se comporta como en el punto 3.
class ArmyController
{
public:
	enum class Reason { None = 0, Goal, Danger, Blocked, Timer, Count };

	struct Params
	{
		float w                    = 5.0f;  // peso de la influencia en el coste
		bool  replanEnabled        = true;  // disparadores dinamicos (Danger/Blocked/Timer)
		float influenceRadiusTiles = 6.0f;  // si el enemigo no tiene influenceRadius propio
		float lookaheadTiles       = 8.0f;  // longitud del "tramo proximo" del camino
		float dangerThreshold      = 0.35f; // influencia a partir de la cual un tramo es peligroso
		float dangerIncrease       = 0.20f; // ... y cuanto debe haber subido desde que se planifico
		float blockRadiusTiles     = 1.5f;  // enemigo "encima del camino"
		float replanInterval       = 2.0f;  // s, disparador Timer
		float minReplanGap         = 0.3f;  // s, tiempo minimo entre replanificaciones
		float minImprovement       = 0.10f; // un disparador I/E/T solo cambia el plan si el nuevo es un 10 % mas barato
		float arrivedTiles         = 1.5f;  // el lider ha llegado: se deja de replanificar
	};
	Params params;

	ArmyController(Team team = Team::BLUE, Team enemy = Team::RED) : team(team), enemy(enemy) {}

	void setBasePathfinding(Pathfinding* p) { base = p; }  // con w = 0
	void setEnabled(bool on) { enabled = on; }               // false en modo AA1
	bool isEnabled() const { return enabled; }

	void setGoal(World& world, const Vector2& goal);         // Goal: planifica ya
	void followFixedPath(World& world, const std::vector<Vector2>& fixedPath); // ruta de banderas: sin replanificar
	void stop(World& world);                                 // borra el plan (modo AA1)
	void update(World& world, float dt);                     // influencia + disparadores

	Agent* leader(World& world) const;
	bool hasGoal() const { return goalSet; }
	const Vector2& goal() const { return goalPos; }
	const std::vector<Vector2>& path() const { return plan; }
	int replans(Reason r) const { return counts[(int)r]; }
	int totalReplans() const;
	int keptPlans() const { return kept; } // disparos I/E/T en los que el plan actual seguia siendo bueno
	Reason lastReason() const { return last; }
	float lastPlanMs() const { return planMs; }
	float lastPlanCost() const { return planCost; }
	int enemyCount() const { return enemies; }
	bool takeReplanEvent() { bool e = replanEvent; replanEvent = false; return e; } // para el titulo/log de Game
	void resetCounts();

	static const char* reasonName(Reason r);

	// Pinta en el mapa de influencia de `target` la influencia de los agentes de `enemyTeam`.
	// Devuelve cuantos enemigos ha encontrado.
	static int paintEnemyInfluence(World& world, Agent& target, Team enemyTeam, float defaultRadiusTiles);

private:
	void replan(World& world, Reason reason);
	int  progressIndex(const World& world, const Agent& lead);
	float remainingCost(const World& world, const Agent& lead); // coste tactico de seguir con el plan actual

	Team team, enemy;
	Pathfinding* base = nullptr;
	TacticalAStarPathfinding tactical;
	bool enabled = true;

	bool goalSet = false;
	bool fixedPath = false;
	Vector2 goalPos;
	std::vector<Vector2> plan;
	std::vector<float> plannedInfluence; // influencia de cada waypoint cuando se planifico
	int progress = 0;
	float sinceReplan = 1000.0f;

	int counts[(int)Reason::Count] = { 0 };
	Reason last = Reason::None;
	bool replanEvent = false;
	float planMs = 0.0f;
	float planCost = 0.0f;
	int enemies = 0;
	int kept = 0;
};
