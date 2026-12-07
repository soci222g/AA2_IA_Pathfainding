#pragma once
#include <vector>
#include "engine/World.hpp"
#include "engine/Vector2.hpp"

class Pathfinding
{
public:
	struct PathRestult
	{
		bool found;
		std::vector<Vector2> path;
		float cost;
		int exploredNodes;
		float time;
		std::vector<Vector2> exploredOrder; // Possible canvi per casella de mapa
	};

	virtual PathRestult findPath(const Vector2& start, const Vector2& goal, const World& world) = 0;

protected:
	struct Neighbour { int x; int y; float cost; };

	std::vector<Neighbour> neighbours(int x, int y, const World& world) const;

	virtual float heuristic(int ax, int ay, int bx, int by) const;

	void reconstructPath(const std::vector<int>& cameFrom, int goalIdx, const World& world, PathResult& result) const;

	virtual float extraTileCost(int x, int y) const { return 0.0f; }
};

