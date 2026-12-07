#pragma once
#include "Pathfinding.h"


class GreedyPathfinding : public Pathfinding
{
public:
	PathResult findPath(const Vector2& start, const Vector2& goal, const World& world) override;
};
