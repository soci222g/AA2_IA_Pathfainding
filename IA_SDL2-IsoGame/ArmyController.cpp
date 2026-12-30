#include "ArmyController.h"
#include "PathFollowingBehavior.h"
#include "Pathfinding.h"
#include "engine/World.hpp"
#include <algorithm>
#include <cmath>

const char* ArmyController::reasonName(Reason r)
{
	switch (r)
	{
	case Reason::Goal:    return "objetivo nuevo";
	case Reason::Danger:  return "tramo con demasiada influencia";
	case Reason::Blocked: return "enemigo en el camino";
	case Reason::Timer:   return "temporizador";
	default:              return "-";
	}
}

int ArmyController::totalReplans() const
{
	int t = 0;
	for (int i = 1; i < (int)Reason::Count; ++i) t += counts[i];
	return t;
}

void ArmyController::resetCounts()
{
	for (int& c : counts) c = 0;
	kept = 0;
	last = Reason::None;
}

Agent* ArmyController::leader(World& world) const
{
	Agent* first = nullptr;
	for (Agent& a : world.agents)
	{
		if (a.team != team || !a.isAlive()) continue; // AA4: si el lider cae, manda el primero vivo
		if (a.isLeader) return &a;
		if (first == nullptr) first = &a;
	}
	return first;
}

int ArmyController::paintEnemyInfluence(World& world, Agent& target, Team enemyTeam, float defaultRadiusTiles)
{
	target.initInfluence(world); // reinicia a 0 (y ajusta el tamano al mapa)
	int found = 0;
	const float tile = (float)world.tileSize;
	for (const Agent& e : world.agents)
	{
		if (e.team != enemyTeam || !e.isAlive()) continue;
		found++;
		const float radius = (e.influenceRadius > 0.0f ? e.influenceRadius : defaultRadiusTiles * tile);
		const int r = (int)std::ceil(radius / tile);
		int ex, ey;
		world.worldToTile(e.position, ex, ey);
		for (int y = ey - r; y <= ey + r; ++y)
		{
			for (int x = ex - r; x <= ex + r; ++x)
			{
				if (!world.inBounds(x, y)) continue;
				// Maxima en la posicion del enemigo y decreciente (lineal) con la distancia.
				float d = distance(world.tileCenter(x, y), e.position);
				float v = 1.0f - d / radius;
				if (v > target.influenceAt(x, y)) target.setInfluence(x, y, v);
			}
		}
	}
	return found;
}

float ArmyController::remainingCost(const World& world, const Agent& lead)
{
	// Mismo coste que el A* tactico: movimiento (en casillas) + w * influencia de cada casilla.
	const float tile = (float)world.tileSize;
	int from = std::min(progressIndex(world, lead), (int)plan.size() - 1);
	float cost = distance(lead.position, plan[from]) / tile;
	for (int i = from + 1; i < (int)plan.size(); ++i)
	{
		int tx, ty;
		world.worldToTile(plan[i], tx, ty);
		float inf = std::max(0.0f, lead.influenceAt(tx, ty));
		cost += distance(plan[i - 1], plan[i]) / tile + params.w * inf;
	}
	return cost;
}

int ArmyController::progressIndex(const World& world, const Agent& lead)
{
	(void)world;
	// Waypoint del plan mas cercano al lider, buscando solo hacia delante (no retrocede).
	if (plan.empty()) return 0;
	int best = std::min(progress, (int)plan.size() - 1);
	float bestD = distance(lead.position, plan[best]);
	for (int i = best + 1; i < (int)plan.size() && i <= progress + 12; ++i)
	{
		float d = distance(lead.position, plan[i]);
		if (d < bestD) { bestD = d; best = i; }
	}
	progress = best;
	return best;
}

void ArmyController::replan(World& world, Reason reason)
{
	Agent* lead = leader(world);
	if (lead == nullptr || !goalSet) return;

	Pathfinding* algo = base;
	if (params.w > 0.0f || algo == nullptr)
	{
		tactical.setInfluenceSource(lead);
		tactical.setWeight(params.w);
		algo = &tactical;
	}
	Pathfinding::PathResult r = algo->findPath(lead->position, goalPos, world);

	// Un disparador dinamico (I/E/T) solo cambia el plan si el nuevo es claramente mejor
	// (minImprovement) que seguir con lo que queda del actual, valorado con la influencia
	// de AHORA. Si no, se mantiene el plan: en una rejilla de 8 vecinos hay muchos caminos
	// de igual coste, y cambiar a uno equivalente solo desordena la formacion.
	if (reason != Reason::Goal && !plan.empty() && r.found)
	{
		float keep = remainingCost(world, *lead);
		if (r.cost > keep * (1.0f - params.minImprovement))
		{
			lead->replanTimer = 0.0f;
			sinceReplan = 0.0f;
			kept++;
			return;
		}
	}

	plan = r.path;
	planMs = r.time;
	planCost = r.cost;
	progress = 0;

	plannedInfluence.assign(plan.size(), 0.0f);
	for (size_t i = 0; i < plan.size(); ++i)
	{
		int tx, ty;
		world.worldToTile(plan[i], tx, ty);
		plannedInfluence[i] = lead->influenceAt(tx, ty);
	}

	PathFollowingBehavior::assignPath(world, team, plan); // vacio = linea recta (sin camino)
	lead->replanTimer = 0.0f;
	lead->w = params.w;
	sinceReplan = 0.0f;
	counts[(int)reason]++;
	last = reason;
	replanEvent = true;
}

void ArmyController::setGoal(World& world, const Vector2& g)
{
	goalPos = g;
	goalSet = true;
	fixedPath = false;
	if (Agent* lead = leader(world))
	{
		lead->destination = g;
		lead->reachedDestination = false;
		// Influencia al dia antes de planificar (si el clic llega antes del primer update).
		enemies = paintEnemyInfluence(world, *lead, enemy, params.influenceRadiusTiles);
	}
	if (enabled) replan(world, Reason::Goal);
}

void ArmyController::followFixedPath(World& world, const std::vector<Vector2>& fixed)
{
	plan = fixed;
	plannedInfluence.assign(plan.size(), 0.0f);
	progress = 0;
	goalSet = !plan.empty();
	if (goalSet) goalPos = plan.back();
	fixedPath = true; // la ruta de banderas no se replanifica (se saltaria banderas)
	PathFollowingBehavior::assignPath(world, team, plan);
}

void ArmyController::stop(World& world)
{
	plan.clear();
	plannedInfluence.clear();
	fixedPath = false;
	PathFollowingBehavior::assignPath(world, team, plan);
}

void ArmyController::update(World& world, float dt)
{
	Agent* lead = leader(world);
	if (lead == nullptr) return;

	// 1. Mapa de influencia del equipo (en el mapa del lider), cada frame.
	//    Sin enemigos no se toca: asi el mapa sigue mostrando lo que haya pintado otro codigo.
	bool anyEnemy = false;
	for (const Agent& a : world.agents) if (a.team == enemy && a.isAlive()) { anyEnemy = true; break; }
	enemies = anyEnemy ? paintEnemyInfluence(world, *lead, enemy, params.influenceRadiusTiles) : 0;

	sinceReplan += dt;
	lead->replanTimer += dt;

	if (!enabled || !goalSet || fixedPath || plan.empty()) return;

	// El lider ha llegado: se deja de replanificar.
	if (distance(lead->position, goalPos) < params.arrivedTiles * world.tileSize)
	{
		lead->reachedDestination = true;
		return;
	}
	if (!params.replanEnabled || params.w <= 0.0f || enemies == 0) return;
	if (sinceReplan < params.minReplanGap) return;

	// 2. Disparadores sobre el tramo proximo del camino.
	const float tile = (float)world.tileSize;
	int from = progressIndex(world, *lead);
	float along = 0.0f;
	for (int i = from; i < (int)plan.size(); ++i)
	{
		if (i > from) along += distance(plan[i - 1], plan[i]);
		if (along > params.lookaheadTiles * tile) break;

		int tx, ty;
		world.worldToTile(plan[i], tx, ty);
		float now = lead->influenceAt(tx, ty);
		if (now > params.dangerThreshold && now > plannedInfluence[i] + params.dangerIncrease)
		{
			replan(world, Reason::Danger);
			return;
		}
		// Solo si cuando se planifico ese waypoint estaba lejos de los enemigos (influencia < 0,5):
		// si ya estaba cerca, el A* tactico lo eligio sabiendolo y replanificar no lo cambiaria.
		if (plannedInfluence[i] >= 0.5f) continue;
		for (const Agent& e : world.agents)
		{
			if (e.team == enemy && e.isAlive() && distance(e.position, plan[i]) < params.blockRadiusTiles * tile)
			{
				replan(world, Reason::Blocked);
				return;
			}
		}
	}

	if (lead->replanTimer >= params.replanInterval)
		replan(world, Reason::Timer);
}
