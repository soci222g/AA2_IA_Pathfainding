#pragma once
#include "CompositeBehavior.h"

class Pathfinding;
class PathFollowingBehavior;

// AA3 punto 3: los dos comportamientos compuestos del ejercito.
//
//   aa1 = flocking del AA1: Obstacle 5 + Separation 2 + Alignment 1 + Cohesion 1 + Arrive 1.5
//         (va en linea recta al objetivo -> se queda atascado en la U).
//   aa3 = el mismo flocking, con PathFollowing en lugar de Arrive
//         (sigue el camino de A* sin romper la formacion).
//
// main.cpp los crea una vez y se los pasa a Game (tecla F para cambiar entre ellos);
// la demo sin ventana (--utrap-demo) usa exactamente los mismos.
struct ArmyBehaviors
{
	CompositeBehavior*     aa1 = nullptr;
	CompositeBehavior*     aa3 = nullptr;
	PathFollowingBehavior* pathFollowing = nullptr; // el hijo de aa3, por si se quiere ajustar
};

// `fallback`: algoritmo con el que un agente que no ve el camino del ejercito
// calcula el suyo propio para incorporarse (A*).
ArmyBehaviors createArmyBehaviors(Pathfinding* fallback);

class World;

// El ejercito de main.cpp para las demos sin ventana: 20 agentes azules en una rejilla
// 5x4 separada 4 casillas alrededor del centro del mapa (movidos a la casilla libre mas
// cercana si caen en un obstaculo), todos con `behavior`; el primero es el lider.
void spawnBlueArmy(World& world, CompositeBehavior* behavior);
