#include "UtilityAI.h"
#include "engine/Agent.hpp"
#include "engine/World.hpp"
#include <algorithm>
#include <cmath>

namespace {

float clamp01(float v) { return std::max(0.0f, std::min(1.0f, v)); }

void decide(Agent& a, const Utility::Brain& b, const World& world)
{
	const int n = (int)b.actions.size();
	a.scores.assign(n, 0.0f);
	int best = -1;
	float bestScore = -1.0f;
	for (int i = 0; i < n; ++i)
	{
		if (i != a.discardedAction) a.scores[i] = Utility::score(b.actions[i], a, world);
		const bool bonus = b.inertia && a.committed && i == a.action;
		const float s = a.scores[i] * (bonus ? b.inertiaBonus : 1.0f);
		if (s > bestScore) { bestScore = s; best = i; }
	}

	if (a.committed && best == a.action) return;
	// L'epsilon: sumant dt, dos segons justos poden quedar en 1,9999.
	if (b.inertia && a.committed && a.actionTime + 1e-3f < b.minActionTime)
	{
		const Utility::InputFn emergency = b.actions[best].emergency;
		if (emergency == nullptr || emergency(a, world) <= b.emergencyThreshold) return;
	}
	a.action = best;
	a.committed = true;
	a.actionTime = 0.0f;
	b.actions[best].enter(a, world);
}

} // namespace

float Utility::Curve::eval(float x) const
{
	switch (type)
	{
	case Type::Lineal:    return clamp01(m * x + b);
	case Type::Potencia:  return clamp01(m * std::pow(std::fabs(x - c), k) + b);
	case Type::Logistica: return clamp01(1.0f / (1.0f + std::exp(-k * (x - c))));
	case Type::Campana:   return clamp01(std::exp(-((x - c) / k) * ((x - c) / k)));
	}
	return 0.0f;
}

float Utility::score(const Action& action, const Agent& a, const World& world)
{
	if (action.considerations.empty()) return action.weight;
	float product = 1.0f;
	for (const Consideration& c : action.considerations)
		product *= c.curve.eval(clamp01(c.input(a, world)));
	// Compensacio: retorna part del que es perd pel sol fet de tenir mes consideracions.
	const float makeUp = (1.0f - product) * (1.0f - 1.0f / (float)action.considerations.size());
	return action.weight * (product + makeUp * product);
}

void Utility::think(Agent& a, float dt, const World& world)
{
	const Brain& b = *a.brain;
	if (b.actions.empty()) return;
	if (b.perceive != nullptr) b.perceive(a, dt, world);

	a.actionTime += dt;
	a.discardTimer = std::max(0.0f, a.discardTimer - dt);
	if (a.discardTimer <= 0.0f) a.discardedAction = -1;
	a.decideTimer -= dt;
	if (a.decideTimer <= 1e-4f || !a.committed)
	{
		a.decideTimer = b.decideInterval;
		decide(a, b, world);
	}
	b.actions[a.action].execute(a, dt, world);
}

void Utility::release(Agent& a)
{
	a.committed = false;
}

void Utility::discard(Agent& a, float seconds)
{
	a.discardedAction = a.action;
	a.discardTimer = seconds;
	release(a);
}
