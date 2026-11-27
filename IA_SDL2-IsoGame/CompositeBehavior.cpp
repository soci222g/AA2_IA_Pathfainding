#include "CompositeBehavior.h"
#include "engine/Agent.hpp"
#include <algorithm>

CompositeBehavior::CompositeBehavior(Mode _mode, float _priorityThreshold)
	:mode(_mode), priorityThreshold(_priorityThreshold)
{}

void CompositeBehavior::Add(SteeringBehavior * behavior, float weight)
{
	if (behavior != nullptr)
		children.push_back({ behavior, weight }); 
}

void CompositeBehavior::Remove(SteeringBehavior* behavior)
{
	children.erase(
		std::remove_if(children.begin(), children.end(),
		[behavior](const Child& c) { return c.behavior == behavior; }),
		children.end());
}

void CompositeBehavior::SetMode(Mode newMode)
{
	mode = newMode; 
}

Vector2 CompositeBehavior::GetSteering(Agent* agent, const World& world)
{
	switch (mode)
	{
		case Mode::PrioritizedList:
		{
			float minForce = priorityThreshold * agent->maxForce; 
			for (size_t i = 0; i < children.size(); ++i)
			{
				Vector2 steering = children[i].behavior->GetSteering(agent, world); 

				if (steering.lengthSquared() > minForce * minForce)
					return steering.truncated(agent->maxForce); 
			}
			return Vector2(0.0f, 0.0f);
		}

		case Mode::WeightedBlending:
		{
			Vector2 total(0.0f, 0.0f);

			for (const Child& child : children)
			{
				total = total + child.behavior->GetSteering(agent, world) * child.weight; 
			}
			return total.truncated(agent->maxForce);
		}
	}
	return Vector2();
}

