#pragma once
#include "Pathfinding.h"

class BFSPathfinding : public Pathfinding
{
public:
	
	PathRestult findPath(const Vector2& start, const Vector2& goal, const World& world) override;
};