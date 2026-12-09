#include "PathFollowingBehavior.h"
#include "Pathfinding.h"
#include "engine/World.hpp"
#include <algorithm>
#include <cmath>

PathFollowingBehavior::PathFollowingBehavior(Pathfinding* _fallback, float _waypointRadius, float _lookahead,
                                             float _slowingRadius, float _rejoinRange)
	: fallback(_fallback), waypointRadius(_waypointRadius), lookahead(_lookahead),
	  slowingRadius(_slowingRadius), rejoinRange(_rejoinRange)
{}

bool PathFollowingBehavior::clearPath(const World& world, const Vector2& a, const Vector2& b, float radius)
{
	const Vector2 offsets[5] = { Vector2(0.0f, 0.0f), Vector2(radius, 0.0f), Vector2(-radius, 0.0f),
	                             Vector2(0.0f, radius), Vector2(0.0f, -radius) };
	const float len = distance(a, b);
	const float step = std::max(1.0f, world.tileSize * 0.25f); // 4 muestras por casilla
	const int samples = std::max(1, (int)std::ceil(len / step));
	for (int i = 0; i <= samples; ++i)
	{
		Vector2 p = a + (b - a) * ((float)i / samples);
		for (const Vector2& off : offsets)
		{
			int tx, ty;
			world.worldToTile(p + off, tx, ty);
			if (!world.isWalkable(tx, ty)) return false;
		}
	}
	return true;
}

void PathFollowingBehavior::assignPath(World& world, Team team, const std::vector<Vector2>& path)
{
	for (Agent& agent : world.agents)
	{
		if (agent.team != team) continue;
		agent.path = path;
		agent.pathIndex = -1; // se incorpora en el siguiente GetSteering
	}
}

void PathFollowingBehavior::rejoin(Agent* agent, const World& world)
{
	// Ventana de waypoints donde buscar. Sin ella, en un camino que vuelve cerca del inicio
	// (la ruta de banderas sin destino clicado acaba donde empieza) el agente "veria" el
	// final y se saltaria todo el recorrido.
	const int last = (int)agent->path.size() - 1;
	int lo = 0, hi = last;
	if (agent->pathIndex < 0)
	{
		// Al recibir el camino: solo el tramo inicial (hasta 2*rejoinRange de longitud).
		float len = 0.0f;
		for (hi = 1; hi <= last; ++hi)
		{
			len += distance(agent->path[hi - 1], agent->path[hi]);
			if (len > 2.0f * rejoinRange) break;
		}
		hi = std::min(hi, last);
	}
	else
	{
		// Se ha desviado: alrededor del waypoint que seguia.
		lo = std::max(0, std::min(agent->pathIndex, last) - 6);
		hi = std::min(last, agent->pathIndex + 6);
	}

	// El waypoint de la ventana mas cercano al agente que este ve (y a menos de rejoinRange).
	// Desde ahi avanza con el lookahead normal: asi sigue el camino en vez de cortar en
	// diagonal hacia un waypoint lejano (lo que, con enemigos, podria meterlo en su influencia).
	int best = -1;
	float bestD = rejoinRange;
	for (int i = lo; i <= hi; ++i)
	{
		float d = distance(agent->position, agent->path[i]);
		if (d > bestD) continue;
		if (clearPath(world, agent->position, agent->path[i], agent->radius))
		{
			best = i;
			bestD = d;
		}
	}
	if (best >= 0)
	{
		agent->pathIndex = best;
		return;
	}

	// No ve el camino (hay un muro entre medias): A* hasta el waypoint del ejercito mas
	// cercano y, desde alli, el resto del camino del ejercito. Asi se reune con el grupo
	// en vez de ir al objetivo por su cuenta (y quiza por el otro lado de la U).
	if (fallback != nullptr)
	{
		int nearest = lo;
		for (int i = lo + 1; i <= hi; ++i)
			if (distance(agent->position, agent->path[i]) < distance(agent->position, agent->path[nearest]))
				nearest = i;

		Pathfinding::PathResult r = fallback->findPath(agent->position, agent->path[nearest], world);
		if (r.found && !r.path.empty())
		{
			std::vector<Vector2> joined = r.path;                     // acaba en path[nearest]
			joined.insert(joined.end(), agent->path.begin() + nearest + 1, agent->path.end());
			agent->path = joined;
			agent->pathIndex = (joined.size() > 1) ? 1 : 0;           // [0] es el centro de su casilla
			return;
		}
	}
	agent->pathIndex = 0; // ultimo recurso: ir al principio del camino
}

Vector2 PathFollowingBehavior::arriveTo(const Agent* agent, const Vector2& goal, bool slowDown) const
{
	Vector2 toGoal = goal - agent->position;
	float dist = toGoal.length();
	if (dist < 2.0f)
		return (Vector2(0.0f, 0.0f) - agent->velocity).truncated(agent->maxForce);

	float speed = agent->maxSpeed;
	if (slowDown && dist < slowingRadius)
		speed *= dist / slowingRadius;

	Vector2 desired = toGoal * (1.0f / dist) * speed;
	return (desired - agent->velocity).truncated(agent->maxForce);
}

Vector2 PathFollowingBehavior::GetSteering(Agent* agent, const World& world)
{
	if (agent->path.empty())
	{
		// Sin camino: igual que Arrive (comportamiento del AA1).
		return agent->hasTarget ? arriveTo(agent, agent->target, true) : Vector2(0.0f, 0.0f);
	}

	const int last = (int)agent->path.size() - 1;

	// Incorporarse al camino (al recibirlo) o reincorporarse si ha perdido de vista su waypoint.
	if (agent->pathIndex < 0 || agent->pathIndex > last ||
	    !clearPath(world, agent->position, agent->path[agent->pathIndex], agent->radius))
	{
		rejoin(agent, world);
	}

	// Avanzar: waypoint alcanzado, o el siguiente ya esta a la vista y cerca.
	while (agent->pathIndex < (int)agent->path.size() - 1)
	{
		const Vector2& cur = agent->path[agent->pathIndex];
		const Vector2& next = agent->path[agent->pathIndex + 1];
		bool reached = distance(agent->position, cur) < waypointRadius;
		bool skip = distance(agent->position, next) < lookahead &&
		            clearPath(world, agent->position, next, agent->radius);
		if (!reached && !skip) break;
		agent->pathIndex++;
	}

	const bool onLast = agent->pathIndex >= (int)agent->path.size() - 1;
	return arriveTo(agent, agent->path[agent->pathIndex], onLast);
}
