#include "Perception.h"
#include "PathFollowingBehavior.h"
#include "engine/Agent.hpp"
#include "engine/World.hpp"

// Gruix de la linia de visio (unitats). Molt mes prima que un cos (16): es pot veure un
// enemic per un forat per on no s'hi passa.
static const float kRadiVisio = 4.0f;

bool Perception::veu(const Agent& jo, const Agent& altre, const World& world, float abast)
{
	return altre.isPresent() && distance(jo.position, altre.position) < abast &&
	       PathFollowingBehavior::clearPath(world, jo.position, altre.position, kRadiVisio);
}

const Agent* Perception::veuEnemic(const Agent& jo, const World& world, float abast)
{
	const Agent* millor = nullptr;
	float dMillor = abast;
	for (const Agent& altre : world.agents)
	{
		if (altre.team == jo.team || altre.team == Team::NONE) continue;
		// Buscant nomes dins de dMillor, la linia de visio (cara) es mira pocs cops.
		if (!veu(jo, altre, world, dMillor)) continue;
		millor = &altre;
		dMillor = distance(jo.position, altre.position);
	}
	return millor;
}

bool Perception::sentAvis(const Agent& jo, const World& world, float abast, Vector2& on)
{
	bool sentit = false;
	float dMillor = abast;
	for (const Agent& altre : world.agents)
	{
		if (&altre == &jo || altre.team != jo.team || !altre.isAlive() || !altre.alerting) continue;
		float d = distance(jo.position, altre.position);
		if (d >= dMillor) continue;
		dMillor = d;
		on = altre.lastKnownPos;
		sentit = true;
	}
	return sentit;
}

const Agent* Perception::perId(const World& world, int id)
{
	if (id < 0) return nullptr;
	for (const Agent& a : world.agents)
		if (a.id == id) return &a;
	return nullptr;
}
