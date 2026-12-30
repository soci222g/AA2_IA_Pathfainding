#pragma once
#include "engine/Vector2.hpp"

class Agent;
class World;
class CompositeBehavior;
class Pathfinding;

// AA4: moviments que comparteixen els guardies (GuardFSM) i el lladre (ThiefAI).
// Cada funcio nomes modifica l'agent que rep. L'A* i els comportaments son compartits
// perque no guarden res de cap agent.
namespace AgentMoves
{
	// Obstacle 5 + Separation 2 + PathFollowing 1,5: per anar a algun lloc.
	CompositeBehavior* compCami();

	// Frena i es queda on es: cami buit i target = la propia posicio.
	void atura(Agent& a);

	// Si la casella de `p` esta bloquejada (p. ex. un punt de ruta sobre un arbre), el centre de
	// la casella lliure mes propera; si no, el mateix p.
	Vector2 puntLliure(const World& world, const Vector2& p);

	// Calcula el cami PROPI fins a `desti` (que queda a a.target). False si no n'hi ha.
	// Sense `algorisme`, fa servir l'A* normal.
	bool vesA(Agent& a, const Vector2& desti, const World& world, Pathfinding* algorisme = nullptr);

	// Es a menys de 0,75 caselles de a.target?
	bool haArribat(const Agent& a, const World& world);
}
