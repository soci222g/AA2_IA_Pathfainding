#include "AgentMoves.h"
#include "AStar.h"
#include "CompositeBehavior.h"
#include "ObstacleBehavior.h"
#include "PathFollowingBehavior.h"
#include "SeparationBehavior.h"
#include "engine/World.hpp"

namespace {

const float kArriba = 0.75f; // caselles: a aquesta distancia, un punt compta com a assolit

// L'A* i els comportaments no guarden res de cap agent: n'hi ha prou amb un per a tots.
AStarPathfinding& aEstrella()
{
	static AStarPathfinding a;
	return a;
}

PathFollowingBehavior* segueixCami()
{
	static PathFollowingBehavior* p = new PathFollowingBehavior(&aEstrella());
	return p;
}

// Agents aturats: nomes frenar, i fort (amb pes 1,5 trigaria mes d'un segon a parar). Sense
// Obstacle ni Separation, que vora un arbre o un company l'empenyerien fora del lloc.
CompositeBehavior* compAturat()
{
	static CompositeBehavior* c = nullptr;
	if (c == nullptr)
	{
		c = new CompositeBehavior(CompositeBehavior::Mode::WeightedBlending);
		c->Add(segueixCami(), 10.0f);
	}
	return c;
}

} // namespace

// El mateix compost que les patrulles, amb PathFollowing en lloc de Patrol.
CompositeBehavior* AgentMoves::compCami()
{
	static CompositeBehavior* c = nullptr;
	if (c == nullptr)
	{
		c = new CompositeBehavior(CompositeBehavior::Mode::WeightedBlending);
		c->Add(new ObstacleBehavior(), 5.0f);
		c->Add(new SeparationBehaviour(), 2.0f);
		c->Add(segueixCami(), 1.5f);
	}
	return c;
}

void AgentMoves::atura(Agent& a)
{
	a.behavior = compAturat();
	a.path.clear();
	a.pathIndex = -1;
	a.target = a.position;
	a.hasTarget = true;
	if (a.velocity.length() < 20.0f) a.velocity = Vector2(0.0f, 0.0f);
}

Vector2 AgentMoves::puntLliure(const World& world, const Vector2& p)
{
	int x, y;
	world.worldToTile(p, x, y);
	if (world.isWalkable(x, y)) return p;
	Vector2 millor = p;
	float dMillor = 1e9f;
	for (int ty = y - 2; ty <= y + 2; ++ty)
		for (int tx = x - 2; tx <= x + 2; ++tx)
		{
			float d = distance(world.tileCenter(tx, ty), p);
			if (world.isWalkable(tx, ty) && d < dMillor) { dMillor = d; millor = world.tileCenter(tx, ty); }
		}
	return millor;
}

bool AgentMoves::vesA(Agent& a, const Vector2& desti, const World& world, Pathfinding* algorisme)
{
	if (algorisme == nullptr) algorisme = &aEstrella();
	a.behavior = compCami();
	a.target = puntLliure(world, desti);
	a.hasTarget = true;
	Pathfinding::PathResult r = algorisme->findPath(a.position, a.target, world);
	a.path = r.path;
	a.pathIndex = -1;
	if (!r.found || a.path.empty())
	{
		a.path.clear();
		return false;
	}
	a.path.back() = a.target; // el punt exacte, no el centre de la casella
	// El [0] es el centre de la casella on ja es: anar-hi faria un pas enrere a cada recalcul.
	a.pathIndex = a.path.size() > 1 ? 1 : 0;
	return true;
}

bool AgentMoves::haArribat(const Agent& a, const World& world)
{
	return distance(a.position, a.target) < kArriba * world.tileSize;
}
