#include "GreedyBest-FirstSearch.h"
#include <queue>
#include <functional>
#include <chrono>

Pathfinding::PathResult GreedyPathfinding::findPath(const Vector2& start, const Vector2& goal, const World& world)
{
	PathResult result;
	auto t0 = std::chrono::steady_clock::now();

	int sx, sy, gx, gy;
	world.worldToTile(start, sx, sy);
	world.worldToTile(goal, gx, gy);
	if (!world.isWalkable(sx, sy) || !world.isWalkable(gx, gy)) return result;

	const int W = world.widthTiles;
	const int total = W * world.heightTiles;
	const int startIdx = sy * W + sx;
	const int goalIdx = gy * W + gx;

	std::vector<int> cameFrom(total, -1);
	std::vector<bool> discovered(total, false);

	typedef std::pair<float, int> Entry; // (heuristica, indice): solo importa h, no el coste acumulado
	std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;

	discovered[startIdx] = true;
	open.push({ heuristic(sx, sy, gx, gy), startIdx });

	while (!open.empty())
	{
		int cur = open.top().second;
		open.pop();
		int cx = cur % W, cy = cur / W;

		result.exploredNodes++;
		result.exploredOrder.push_back(world.tileCenter(cx, cy));

		if (cur == goalIdx)
		{
			reconstructPath(cameFrom, goalIdx, world, result);
			break;
		}

		for (const Neighbour& n : neighbours(cx, cy, world))
		{
			int ni = n.y * W + n.x;
			if (discovered[ni]) continue;
			discovered[ni] = true;
			cameFrom[ni] = cur;
			open.push({ heuristic(n.x, n.y, gx, gy), ni });
		}
	}

	result.time = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
	return result;
}
