#pragma once
#include "SteeringBehavior.h"

class ObstacleBehavior : public SteeringBehavior
{
public:
	ObstacleBehavior(float _avoidanceRadius = 64.0f); // radio de deteccion de obstaculos
	Vector2 GetSteering(Agent* agent, const World& world) override;

private:
	float avoidanceRadius;
};

