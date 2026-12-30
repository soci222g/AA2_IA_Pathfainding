#include "RedTeam.h"
#include "ObstacleBehavior.h"
#include "SeparationBehavior.h"
#include "GuardFSM.h"
#include "engine/World.hpp"
#include "engine/Agent.hpp"
#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <sstream>

Vector2 PatrolBehavior::GetSteering(Agent* agent, const World& world)
{
	(void)world;
	if (agent->patrolPoints.empty()) return Vector2(0.0f, 0.0f);
	if (agent->pointIndex < 0 || agent->pointIndex >= (int)agent->patrolPoints.size()) agent->pointIndex = 0;

	if (distance(agent->position, agent->patrolPoints[agent->pointIndex]) < arriveRadius)
		agent->pointIndex = (agent->pointIndex + 1) % (int)agent->patrolPoints.size();

	// Seek al punto de patrulla actual (sin frenar: la patrulla no se detiene).
	agent->target = agent->patrolPoints[agent->pointIndex];
	agent->hasTarget = true;
	Vector2 desired = (agent->target - agent->position).normalized() * agent->maxSpeed;
	return (desired - agent->velocity).truncated(agent->maxForce);
}

namespace RedTeam
{
	std::string patrolsPathFor(const std::string& mapPath)
	{
		size_t dot = mapPath.find_last_of('.');
		size_t slash = mapPath.find_last_of("/\\");
		if (dot == std::string::npos || (slash != std::string::npos && dot < slash)) return mapPath + ".patrols";
		return mapPath.substr(0, dot) + ".patrols";
	}

	bool loadPatrols(const std::string& patrolsPath, std::vector<Route>& routes)
	{
		std::ifstream in(patrolsPath);
		if (!in) return false;
		std::string line;
		while (std::getline(in, line))
		{
			size_t hash = line.find('#');
			if (hash != std::string::npos) line = line.substr(0, hash);
			std::istringstream ss(line);
			std::string word;
			if (!(ss >> word) || (word != "patrol" && word != "guard")) continue;
			Route r;
			r.guard = (word == "guard");
			// Opciones antes de las coordenadas: "radius R" y/o "speed S".
			for (;;)
			{
				std::streampos pos = ss.tellg();
				std::string opt;
				if (ss >> opt && opt == "radius") ss >> r.radiusTiles;
				else if (!ss.fail() && opt == "speed") ss >> r.speed;
				else { ss.clear(); ss.seekg(pos); break; }
			}
			int x, y;
			while (ss >> x >> y) r.points.push_back({ x, y });
			if (!r.points.empty()) routes.push_back(r);
		}
		return true;
	}

	CompositeBehavior* createRedBehavior()
	{
		CompositeBehavior* c = new CompositeBehavior(CompositeBehavior::Mode::WeightedBlending);
		c->Add(new ObstacleBehavior(), 5.0f);
		c->Add(new SeparationBehaviour(), 2.0f);
		c->Add(new PatrolBehavior(), 1.5f);
		return c;
	}

	void spawn(World& world, const std::vector<Route>& routes, CompositeBehavior* behavior,
	           float influenceRadiusTiles, float patrolSpeed)
	{
		for (const Route& route : routes)
		{
			Agent a;
			a.team = Team::RED;
			a.behavior = behavior;
			a.maxSpeed = (route.speed > 0.0f ? route.speed : patrolSpeed);
			a.influenceRadius = (route.radiusTiles > 0.0f ? route.radiusTiles : influenceRadiusTiles) * world.tileSize;
			for (const TilePoint& p : route.points)
			{
				int x = std::max(0, std::min(world.widthTiles - 1, p.x));
				int y = std::max(0, std::min(world.heightTiles - 1, p.y));
				a.patrolPoints.push_back(world.tileCenter(x, y));
			}
			a.position = a.patrolPoints.front();
			a.pointIndex = a.patrolPoints.size() > 1 ? 1 : 0;
			if (route.guard)
			{
				// AA4: guardia con FSM. Su base (donde se cura) es el primer punto de la ruta.
				a.walkSpeed = a.maxSpeed;
				a.basePosition = a.position;
				GuardFSM::canviaEstat(a, GuardFSM::patrulla);
			}
			world.agents.push_back(a);
		}
	}
}
