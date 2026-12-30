#include "AlignmentBehavior.h"
#include "engine/World.hpp"

AlignmentBehavior::AlignmentBehavior(float _neighborRad): neighborRad(_neighborRad)
{}

Vector2 AlignmentBehavior::GetSteering(Agent* agent, const World& world)
{
	Vector2 velocitySum(0.0f, 0.0f); 
	int neighbors = 0; 

	for (const Agent& other : world.agents)
	{
		if (!other.isAlive()) continue; // AA4: los caidos no cuentan como vecinos
		if (agent->team == other.team)
		{
			if ((&other != agent) &&
				(distance(agent->position, other.position) < neighborRad)) // si esta dentro del radio de vecinos
			{
				velocitySum = velocitySum + other.velocity;
				neighbors++;
			}
		}
	}

	if (neighbors == 0)
	{
		return Vector2(0.0f, 0.0f); //si no tiene vecinos devolvemos 0
	}

	Vector2 avgVelocity = velocitySum * (1.0f / neighbors); //velocidad media solo del grupo
	return Vector2((avgVelocity - agent->velocity).truncated(agent->maxForce));
}
