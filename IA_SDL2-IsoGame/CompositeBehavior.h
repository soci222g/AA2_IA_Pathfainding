#pragma once
#include "SteeringBehavior.h"
#include <vector>

class CompositeBehavior : public SteeringBehavior
{
public:
	enum class Mode {WeightedBlending, PrioritizedList};

	CompositeBehavior(Mode mode = Mode::WeightedBlending, float priorityThreshold = 0.05f);

	void Add(SteeringBehavior* behavior, float weight); 
	void Remove(SteeringBehavior* behavior);

	void SetMode(Mode newMode); 

	Vector2 GetSteering(Agent* agent, const World& world) override; 

private: 
	struct Child
	{
		SteeringBehavior* behavior; 
		float weight; 
	};

	std::vector<Child> children; 
	Mode mode; 
	float priorityThreshold; //este threshold sirve para ignorar fuerzas pequeñas en la Prioritized List
};

