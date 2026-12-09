#include "ArmyBehaviors.h"
#include "ObstacleBehavior.h"
#include "SeparationBehavior.h"
#include "AlignmentBehavior.h"
#include "CohesionBehaviour.h"
#include "ArriveBehaviour.h"
#include "PathFollowingBehavior.h"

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
