#pragma once
#include "SteeringBehavior.h"
#include "CompositeBehavior.h"
#include "engine/Vector2.hpp"
#include <string>
#include <vector>

class World;
class Agent;

// AA3 punto 4: el equipo rojo, que patrulla el mapa con steering del AA1.
//
// PatrolBehavior es un SteeringBehavior: va hacia Agent::patrolPoints[pointIndex] y,
// al llegar, pasa al siguiente (en bucle). Se combina en un CompositeBehavior con
// Obstacle y Separation, igual que el flocking azul (createRedBehavior).
//
// Las rutas se leen de un archivo junto al mapa, data/maps/<mapa>.patrols, para no
// tocar MapLoader ni el formato .map. Formato (una linea por soldado rojo):
//     patrol [radius R] [speed S] x1 y1 x2 y2 [x3 y3 ...]   # casillas; la ruta vuelve al primer punto
// `radius R` (opcional): radio de influencia de ese soldado, en casillas.
// `speed S` (opcional): velocidad de patrulla en unidades/s (los azules van a 400).
// Sin ellos se usan los valores por defecto de spawn().
//     guard [radius R] [speed S] x1 y1 x2 y2 ...            # AA4: igual, pero con maquina de estados (GuardFSM)
// Lineas vacias y las que empiezan por '#' se ignoran. Un mapa sin .patrols no tiene rojos.
class PatrolBehavior : public SteeringBehavior
{
public:
	PatrolBehavior(float arriveRadius = 32.0f) : arriveRadius(arriveRadius) {}
	Vector2 GetSteering(Agent* agent, const World& world) override;

private:
	float arriveRadius; // a esta distancia (unidades de mundo) el punto cuenta como alcanzado
};

namespace RedTeam
{
	struct TilePoint { int x; int y; };
	struct Route
	{
		std::vector<TilePoint> points;
		float radiusTiles = 0.0f; // 0 = radio por defecto
		float speed = 0.0f;       // 0 = velocidad por defecto
		bool guard = false;       // AA4: linea `guard` (con FSM) en vez de `patrol`
	};

	// Lee las rutas del archivo .patrols. Devuelve false si no existe (mapa sin rojos).
	bool loadPatrols(const std::string& patrolsPath, std::vector<Route>& routes);

	// Ruta del archivo .patrols que corresponde a un .map (cambia la extension).
	std::string patrolsPathFor(const std::string& mapPath);

	// Obstacle 5 + Separation 2 + Patrol 1.5 (WeightedBlending).
	CompositeBehavior* createRedBehavior();

	// Crea un agente rojo por ruta, en el primer punto, con sus patrolPoints en
	// coordenadas de mundo, velocidad de patrulla y radio de influencia.
	void spawn(World& world, const std::vector<Route>& routes, CompositeBehavior* behavior,
	           float influenceRadiusTiles = 6.0f, float patrolSpeed = 200.0f);
}
