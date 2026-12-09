#include "Pathfinding.h"
#include <algorithm>
#include <cmath>

static const float kDiagonalCost = 1.41421356f;

std::vector<Pathfinding::Neighbour> Pathfinding::neighbours(int x, int y, const World& world) const
{
	static const int dx[8] = { 1, -1, 0,  0, 1,  1, -1, -1 };
	static const int dy[8] = { 0,  0, 1, -1, 1, -1,  1, -1 };

	std::vector<Neighbour> result;
	result.reserve(8);

	for (int i = 0; i < 8; ++i)
	{
		int nx = x + dx[i];
		int ny = y + dy[i];

		if (!world.isWalkable(nx, ny)) continue; // tambien descarta fuera de mapa

		bool diagonal = (dx[i] != 0 && dy[i] != 0);
		// En diagonal, los dos tiles ortogonales tambien deben ser caminables
		// (igual que canOccupy en Agent.cpp, que impide cortar esquinas).
		if (diagonal && (!world.isWalkable(x + dx[i], y) || !world.isWalkable(x, y + dy[i])))
			continue;

		result.push_back({ nx, ny, (diagonal ? kDiagonalCost : 1.0f) + extraTileCost(nx, ny) });
	}
	return result;
}

void Pathfinding::reconstructPath(const std::vector<int>& cameFrom, int goalIdx, const World& world, PathResult& result) const
{
	// Del objetivo hacia el inicio (cameFrom[start] == -1 corta el bucle).
	std::vector<int> reversed;
	for (int cur = goalIdx; cur != -1; cur = cameFrom[cur])
		reversed.push_back(cur);
	std::reverse(reversed.begin(), reversed.end());

	const int W = world.widthTiles;
	result.path.clear();
	result.cost = 0.0f;

	for (size_t i = 0; i < reversed.size(); ++i)
	{
		int x = reversed[i] % W;
		int y = reversed[i] / W;
		result.path.push_back(world.tileCenter(x, y));

		if (i > 0)
		{
			int px = reversed[i - 1] % W;
			int py = reversed[i - 1] / W;
			bool diagonal = (x != px && y != py);
			result.cost += (diagonal ? kDiagonalCost : 1.0f) + extraTileCost(x, y);
		}
	}
	result.found = true;
}

float Pathfinding::heuristic(int ax, int ay, int bx, int by) const
{
	float dx = (float)std::abs(ax - bx);
	float dy = (float)std::abs(ay - by);
	return (dx + dy) + (kDiagonalCost - 2.0f) * std::min(dx, dy);
}