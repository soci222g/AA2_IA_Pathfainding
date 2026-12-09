#pragma once
#include "SteeringBehavior.h"
#include "engine/Agent.hpp"
#include "engine/Vector2.hpp"
#include <vector>

class Pathfinding;

// AA3 punto 3: seguimiento de caminos dentro de la jerarquia de steering (patron composite).
//
// Es un SteeringBehavior mas: se anade a un CompositeBehavior junto a Obstacle,
// Separation, Alignment y Cohesion (en lugar de Arrive), asi que el ejercito sigue
// el camino sin dejar de moverse en formacion.
//
// Cada agente sigue SU copia del camino (Agent::path) con su propio Agent::pathIndex:
//   - pathIndex < 0 -> el agente aun no se ha incorporado al camino: busca el waypoint
//     mas avanzado que ve (linea de vision) dentro de rejoinRange. Si no ve ninguno
//     (p. ej. empezo dentro de la U, al otro lado de un muro), calcula su propio camino
//     con `fallback` (A*) hasta el final del camino del ejercito.
//   - Avanza al siguiente waypoint cuando esta cerca del actual, o cuando ya ve el
//     siguiente y lo tiene a menos de `lookahead` (suaviza las esquinas del camino).
//   - Si el flocking lo empuja y pierde de vista su waypoint, se vuelve a incorporar.
//   - En los waypoints intermedios va a velocidad maxima; en el ultimo frena (Arrive).
// Sin camino (p. ej. A* no encontro ninguno) se comporta como Arrive hacia agent->target.
class PathFollowingBehavior : public SteeringBehavior
{
public:
	PathFollowingBehavior(Pathfinding* fallback = nullptr,
	                      float waypointRadius = 40.0f,   // ~0.6 casillas
	                      float lookahead      = 192.0f,  // 3 casillas
	                      float slowingRadius  = 200.0f,  // igual que ArriveBehaviour
	                      float rejoinRange    = 512.0f); // 8 casillas

	Vector2 GetSteering(Agent* agent, const World& world) override;

	// Linea de vision "gruesa": un cuerpo de radio `radius` puede ir en linea recta de a
	// a b sin tocar casillas bloqueadas (misma comprobacion de 4 puntos que Agent::update).
	static bool clearPath(const World& world, const Vector2& a, const Vector2& b, float radius);

	// Da a todos los agentes de `team` una copia de `path` y los marca para incorporarse
	// (pathIndex = -1). Con path vacio, los agentes vuelven a ir en linea recta al target.
	static void assignPath(World& world, Team team, const std::vector<Vector2>& path);

private:
	void rejoin(Agent* agent, const World& world);
	Vector2 arriveTo(const Agent* agent, const Vector2& goal, bool slowDown) const;

	Pathfinding* fallback;
	float waypointRadius;
	float lookahead;
	float slowingRadius;
	float rejoinRange;
};
