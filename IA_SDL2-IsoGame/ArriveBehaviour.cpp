#include "ArriveBehaviour.h"
#include "engine/World.hpp"

ArriveBehaviour::ArriveBehaviour(float _slowingRadius) : slowingRadius(_slowingRadius)
{}

Vector2 ArriveBehaviour::GetSteering(Agent* agent, const World& world)
{
	if (!agent->hasTarget)
	{
		return Vector2(0.0f, 0.0f); // No target, no steering
	}

	Vector2 toTarget = agent->target - agent->position;
	float distanceToTarget = distance(agent->target, agent->position);

	if (distanceToTarget < 2.0f)
	{
		//ya hemos llegado: frenamos del todo
		return Vector2((Vector2(0.0f, 0.0f) - agent->velocity).truncated(agent->maxForce));
	}

	float speedFactor = 1.0f;
	if (distanceToTarget < slowingRadius)
	{
		speedFactor = distanceToTarget / slowingRadius; //cuanto mas cerca, mas lento
	}

	float arriveSpeed = agent->maxSpeed * speedFactor;

	//Seek pero con arriveSpeed en vez de maxSpeed
	Vector2 desiredVelocity = toTarget * (1.0f / distanceToTarget) * arriveSpeed;
	return Vector2((desiredVelocity - agent->velocity).truncated(agent->maxForce));
}