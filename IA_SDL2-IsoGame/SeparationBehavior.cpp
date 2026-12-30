#include "SeparationBehavior.h"
#include "engine/World.hpp"

SeparationBehaviour::SeparationBehaviour(float _neighborRad) : neighborRad(_neighborRad)
{}

Vector2 SeparationBehaviour::GetSteering(Agent* agent, const World& world)
{
	Vector2 separationVector(0.0f, 0.0f);
	int neighbors = 0;

	for (const Agent& other : world.agents)
	{
		if (!other.isAlive()) continue; // AA4: els caiguts no compten com a veins
		if (agent->team == other.team)
		{
			float dist = distance(agent->position, other.position);
			if ((&other != agent) &&
				(distance(agent->position, other.position) < neighborRad))
			{
				Vector2 fleeVector = agent->position - other.position;
				float pushStrength = 1.0f - (dist / neighborRad); // Això fa que quan més  a prop estiguin els agents, amb més força es separaran
				separationVector = separationVector + fleeVector.normalized() * pushStrength;
				neighbors++;
			}
		}
	}

	if (neighbors == 0 || separationVector.lengthSquared() == 0.0f)
	{
		return Vector2(0.0f, 0.0f); //si no tiene vecinos devolvemos 0
	}

	Vector2 desiredVelocity = separationVector * agent->maxSpeed;

	if (desiredVelocity.lengthSquared() > agent->maxSpeed * agent->maxSpeed)
	{
		desiredVelocity = desiredVelocity.normalized() * agent->maxSpeed;
	}

	return Vector2((desiredVelocity - agent->velocity).truncated(agent->maxForce));
}