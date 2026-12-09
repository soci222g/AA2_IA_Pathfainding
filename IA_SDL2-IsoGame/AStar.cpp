#include "AStar.h"
#include <queue>
#include <functional>
#include <limits>
#include <chrono>


Pathfinding::PathResult AStarPathfinding::findPath(const Vector2& start, const Vector2& goal, const World& world)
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

	std::vector<float> g(total, std::numeric_limits<float>::infinity());
	std::vector<int> cameFrom(total, -1);
	std::vector<bool> closed(total, false);

	typedef std::pair<float, int> Entry; // (f = g + h, indice)
	std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;

	g[startIdx] = 0.0f;
	open.push({ heuristic(sx, sy, gx, gy), startIdx });

	while (!open.empty())
	{
		int cur = open.top().second;
		open.pop();

		if (closed[cur]) continue; // entrada obsoleta
		closed[cur] = true;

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
			if (closed[ni]) continue;
			float newG = g[cur] + n.cost;
			if (newG < g[ni])
			{
				g[ni] = newG;
				cameFrom[ni] = cur;
				open.push({ newG + heuristic(n.x, n.y, gx, gy), ni });
			}
		}
	}

	result.time = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
	return result;
}
