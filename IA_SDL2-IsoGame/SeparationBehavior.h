#pragma once
#include "SteeringBehavior.h"

class SeparationBehaviour : public SteeringBehavior
{
public:
	SeparationBehaviour(float _neighborRad = 64.0f); // radio mas pequeño que alignment/cohesion para que solo se aparten si estan muy cerca
	Vector2 GetSteering(Agent* agent, const World& world) override;

private:
	float neighborRad;
};