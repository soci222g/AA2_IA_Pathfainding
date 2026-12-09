#include "ArmyBehaviors.h"
#include "ObstacleBehavior.h"
#include "SeparationBehavior.h"
#include "AlignmentBehavior.h"
#include "CohesionBehaviour.h"
#include "ArriveBehaviour.h"
#include "PathFollowingBehavior.h"
#include "engine/World.hpp"
#include <algorithm>
#include <cstdlib>

ArmyBehaviors createArmyBehaviors(Pathfinding* fallback)
{
	ArmyBehaviors b;

	// Los hijos de flocking se comparten entre los dos compuestos (no guardan estado).
	SteeringBehavior* obstacle   = new ObstacleBehavior();
	SteeringBehavior* separation = new SeparationBehaviour();
	SteeringBehavior* alignment  = new AlignmentBehavior();
	SteeringBehavior* cohesion   = new CohesionBehaviour();

	// AA1: flocking + Arrive (mismos pesos que tenia main.cpp).
	b.aa1 = new CompositeBehavior(CompositeBehavior::Mode::WeightedBlending);
	b.aa1->Add(obstacle, 5.0f);
	b.aa1->Add(separation, 2.0f);
	b.aa1->Add(alignment, 1.0f);
	b.aa1->Add(cohesion, 1.0f);
	b.aa1->Add(new ArriveBehaviour(), 1.5f);

	// AA3: el mismo flocking, con PathFollowing en el lugar de Arrive.
	b.pathFollowing = new PathFollowingBehavior(fallback);
	b.aa3 = new CompositeBehavior(CompositeBehavior::Mode::WeightedBlending);
	b.aa3->Add(obstacle, 5.0f);
	b.aa3->Add(separation, 2.0f);
	b.aa3->Add(alignment, 1.0f);
	b.aa3->Add(cohesion, 1.0f);
	b.aa3->Add(b.pathFollowing, 1.5f);

	return b;
}

void spawnBlueArmy(World& world, CompositeBehavior* behavior)
{
	const int offsets[20][2] = { { -8, -8 },{ -4, -8 },{ 0, -8 },{ 4, -8 },{ 8, -8 },
		{ -8, -4 },{ -4, -4 },{ 0, -4 },{ 4, -4 },{ 8, -4 },
		{ -8,  0 },{ -4,  0 },{ 0,  0 },{ 4,  0 },{ 8,  0 },
		{ -8,  4 },{ -4,  4 },{ 0,  4 },{ 4,  4 },{ 8,  4 } };
	bool first = true;
	for (const auto& o : offsets)
	{
		int x = world.widthTiles / 2 + o[0], y = world.heightTiles / 2 + o[1];
		if (!world.isWalkable(x, y))
		{
			bool found = false;
			for (int r = 1; r < std::max(world.widthTiles, world.heightTiles) && !found; ++r)
				for (int dy = -r; dy <= r && !found; ++dy)
					for (int dx = -r; dx <= r && !found; ++dx)
						if (std::max(std::abs(dx), std::abs(dy)) == r && world.isWalkable(x + dx, y + dy))
						{
							x += dx; y += dy; found = true;
						}
		}
		Agent a;
		a.position = world.tileCenter(x, y);
		a.behavior = behavior;
		a.team = Team::BLUE;
		a.isLeader = first;
		first = false;
		world.agents.push_back(a);
	}
}
