#include "BFS.h"
#include <queue>
#include <chrono>
Pathfinding::PathRestult BFSPathfinding::findPath(const Vector2& start, const Vector2& goal, const World& world)
{
	PathRestult result;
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
	std::vector<bool> visited(total, false);
	std::queue<int> frontier;

	visited[startIdx] = true;
	frontier.push(startIdx);

	while (!frontier.empty())
	{
		int cur = frontier.front();
		frontier.pop();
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
			if (visited[ni]) continue;
			visited[ni] = true;
			cameFrom[ni] = cur;
			frontier.push(ni);
		}
	}

	result.time = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
	return result;
}
