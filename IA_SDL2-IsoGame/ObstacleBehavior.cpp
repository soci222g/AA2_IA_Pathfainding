#include "ObstacleBehavior.h"
#include "engine/World.hpp"
#include "engine/Agent.hpp"

ObstacleBehavior::ObstacleBehavior(float _avoidanceRadius) : avoidanceRadius(_avoidanceRadius)
{}

Vector2 ObstacleBehavior::GetSteering(Agent* agent, const World& world)
{
    int agentX, agentY;
    world.worldToTile(agent->position, agentX, agentY);

    Vector2 totalRepulsion(0.0f, 0.0f);
    bool obstacleDetected = false;

    //Comprovem les 8 caselles del voltant de l'agent
    for (int proxY = -1; proxY <= 1; ++proxY)
    {
        for (int proxX = -1; proxX <= 1; ++proxX)
        {
            if (proxX == 0 && proxY == 0) continue; //la casella de l'agent no cal comprobarla

            int targetX = agentX + proxX;
            int targetY = agentY + proxY;

            if (!world.isWalkable(targetX, targetY))
            {
                //Calculem la distància real cap al centre de l'obstacle
                Vector2 obstacleCenter = world.tileCenter(targetX, targetY);
                Vector2 toAgent = agent->position - obstacleCenter;
                float dist = toAgent.length();

                if (dist < avoidanceRadius && dist > 0.001f)
                {
                    obstacleDetected = true;
                    //com més a prop del obstacle està l'agent, més l'empeny cap a fora
                    float force = (avoidanceRadius - dist) / avoidanceRadius;
                    totalRepulsion += toAgent.normalized() * force;
                }
            }
        }
    }

    if (obstacleDetected)
    {
        //Vector per moure's lateralment respecte a l'obstacle (perpendicular a la repulsió)
        Vector2 tangent(-totalRepulsion.y, totalRepulsion.x);

        //Mirem cap a on volia anar l'agent inicialment (heading)
        Vector2 headingDir(std::cos(agent->heading), std::sin(agent->heading));

        //Fem que el lliscament coincideixi amb la direcció que ja portava, per a que no vagi cap enrere
        if (tangent.x * headingDir.x + tangent.y * headingDir.y < 0.0f)
        {
            tangent = Vector2(totalRepulsion.y, -totalRepulsion.x);
        }

        //Barregem la força de separar-se del obstacle amb la de moure's laterakment
        Vector2 avoidanceForce = totalRepulsion.normalized() + tangent.normalized() * 1.5f;

        Vector2 desiredVelocity = avoidanceForce.normalized() * agent->maxSpeed;
        return (desiredVelocity - agent->velocity).truncated(agent->maxForce);
    }

    return Vector2(0.0f, 0.0f);
}