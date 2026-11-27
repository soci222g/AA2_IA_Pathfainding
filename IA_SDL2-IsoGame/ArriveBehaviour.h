#pragma once
#include "SteeringBehavior.h"

class ArriveBehaviour : public SteeringBehavior
{
public:
	ArriveBehaviour(float _slowingRadius = 200.0f); //radio a partir del cual empieza a frenar
	Vector2 GetSteering(Agent* agent, const World& world) override;

	void SetTarget(const Vector2& _target) { target = _target; }

private:
	float slowingRadius;
	Vector2 target = Vector2(0.0f, 0.0f);
};