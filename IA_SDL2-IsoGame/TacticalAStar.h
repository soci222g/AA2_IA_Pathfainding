#pragma once
#include "AStar.h"

class Agent;

// AA3 punto 4: A* tactico.
//
// Es el A* del punto 1 con otro coste por casilla:
//     coste de entrar en una casilla = coste de moverse (1 o sqrt(2)) + w * influencia
// La influencia se lee del mapa de influencia de un agente (el lider azul, que en
// cada frame pinta en el la influencia de los enemigos). Solo se sobrescribe
// extraTileCost, que Pathfinding ya suma en neighbours() y en reconstructPath(), asi
// que PathResult::cost es el coste tactico. La heuristica octil sigue siendo admisible
// porque el coste extra nunca es negativo.
//   - w = 0 (o sin fuente de influencia): identico al A* del punto 1.
//   - w grande: el camino rodea a los enemigos aunque sea mas largo.
class TacticalAStarPathfinding : public AStarPathfinding
{
public:
	void setInfluenceSource(const Agent* source) { influenceSource = source; }
	void setWeight(float w) { weight = w; }
	float getWeight() const { return weight; }

protected:
	float extraTileCost(int x, int y) const override;

private:
	const Agent* influenceSource = nullptr;
	float weight = 0.0f;
};
