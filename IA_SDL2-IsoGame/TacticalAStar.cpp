#include "TacticalAStar.h"
#include "engine/Agent.hpp"

float TacticalAStarPathfinding::extraTileCost(int x, int y) const
{
	if (influenceSource == nullptr || weight <= 0.0f) return 0.0f;
	float influence = influenceSource->influenceAt(x, y);
	return influence > 0.0f ? weight * influence : 0.0f; // solo cuenta la influencia enemiga (positiva)
}
