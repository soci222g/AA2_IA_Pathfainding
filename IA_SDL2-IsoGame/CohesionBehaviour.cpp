#include "CohesionBehaviour.h"
#include "engine/World.hpp"

CohesionBehaviour::CohesionBehaviour(float _neighborRad) : neighborRad(_neighborRad)
{}

Vector2 CohesionBehaviour::GetSteering(Agent* agent, const World& world)
{
	Vector2 positionSum(0.0f, 0.0f);
	int neighbors = 0;

	for (const Agent& other : world.agents)
	{
		if (!other.isAlive()) continue; // AA4: los caidos no cuentan como vecinos
		if (agent->team == other.team)
		{
			if ((&other != agent) &&
				(distance(agent->position, other.position) < neighborRad))
			{
				positionSum = positionSum + other.position;
				neighbors++;
			}
		}
	}

	if (neighbors == 0)
	{
		return Vector2(0.0f, 0.0f); //si no tiene vecinos devolvemos 0
	}

	Vector2 averagePosition = positionSum * (1.0f / neighbors); //centro de masa del grupo
	Vector2 toCenter = averagePosition - agent->position;

	float length = distance(averagePosition, agent->position);
	if (length == 0.0f)
	{
		return Vector2(0.0f, 0.0f); //ya estamos en el centro
	}

	float speedFactor = length/neighborRad;
	Vector2 cohesionDirection = toCenter * (1.0f / length); //normalizado

	Vector2 desiredVelocity = cohesionDirection * (agent->maxSpeed * speedFactor); //Seek al centro de masa
	return Vector2((desiredVelocity - agent->velocity).truncated(agent->maxForce));
}