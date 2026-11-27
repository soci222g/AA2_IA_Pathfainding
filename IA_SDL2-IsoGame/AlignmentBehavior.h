#pragma once
#include "SteeringBehavior.h"

class AlignmentBehavior : public SteeringBehavior
{
public: 
	AlignmentBehavior(float _neighborRad = 192.0f); //Pongo uno default para no tener que ponerlo en cada constructor 
	Vector2 GetSteering(Agent* agent, const World& world) override; 

private: 
	float neighborRad; 
};