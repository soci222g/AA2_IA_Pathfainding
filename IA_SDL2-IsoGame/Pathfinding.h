#pragma once
#include <vector>
#include "engine/World.hpp"
#include "engine/Vector2.hpp"

class Pathfinding
{
	struct pathRestult
	{
		bool found;
		std::vector<Vector2> path;
		float cost;
		int exploredNodes;
		float time;
		std::vector<Vector2> exploredOrder; // Possible canvi per casella de mapa
	};

	void findPath(const Vector2& start, const Vector2& goal, World world);

	void neighbours();

	void heuristic();

	void reconstructPath();

	float extraTileCost(Vector2 pos);
};

