#include "Dijkstra.h"
#include <queue>
#include <functional>
#include <limits>
#include <chrono>

Pathfinding::PathResult  DijkstraPathfinding::findPath(const Vector2& start, const Vector2& goal, const World& world)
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

	std::vector<float> dist(total, std::numeric_limits<float>::infinity());
	std::vector<int> cameFrom(total, -1);
	std::vector<bool> closed(total, false);

	typedef std::pair<float, int> Entry; // (coste acumulado, indice)
	std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;

	dist[startIdx] = 0.0f;
	open.push({ 0.0f, startIdx });

	while (!open.empty())
	{
		Entry top = open.top();
		open.pop();
		int cur = top.second;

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
			float newDist = dist[cur] + n.cost;
			if (newDist < dist[ni])
			{
				dist[ni] = newDist;
				cameFrom[ni] = cur;
				open.push({ newDist, ni });
			}
		}
	}

	result.time = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
	return result;
}
