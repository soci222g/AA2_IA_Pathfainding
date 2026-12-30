#include "GuardFSM.h"
#include "AgentMoves.h"
#include "CompositeBehavior.h"
#include "Perception.h"
#include "RedTeam.h"
#include "engine/World.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

using namespace AgentMoves;

namespace {

// PATRULLA: el mateix compost que les patrulles de l'AA3.
CompositeBehavior* compPatrulla()
{
	static CompositeBehavior* c = RedTeam::createRedBehavior();
	return c;
}

// Recorda l'enemic que te a la vista.
void apunta(Agent& a, const Agent& enemic)
{
	a.targetId = enemic.id;
	a.lastKnownPos = enemic.position;
	a.lostTimer = 0.0f;
}

// Transicio comuna a tots els estats, i la primera que es mira.
bool haCaigut(Agent& a)
{
	if (a.isAlive()) return false;
	GuardFSM::canviaEstat(a, GuardFSM::abatut);
	return true;
}

bool haVistEnemic(Agent& a, const World& world)
{
	const Agent* e = Perception::veuEnemic(a, world, GuardFSM::config().abastVista * world.tileSize);
	if (e == nullptr) return false;
	apunta(a, *e);
	GuardFSM::canviaEstat(a, GuardFSM::persegueix);
	return true;
}

bool haSentitAvis(Agent& a, const World& world)
{
	if (a.deafTimer > 0.0f) return false;
	if (!Perception::sentAvis(a, world, GuardFSM::config().abastAvis * world.tileSize, a.lastKnownPos)) return false;
	GuardFSM::canviaEstat(a, GuardFSM::investiga);
	return true;
}

bool estaMalferit(Agent& a)
{
	if (a.health >= GuardFSM::config().vidaRetirada * a.maxHealth) return false;
	GuardFSM::canviaEstat(a, GuardFSM::retirada);
	return true;
}

// Va cap al punt de la ruta mes proper on es pugui arribar i el deixa a pointIndex.
bool vesAlPuntMesProper(Agent& a, const World& world)
{
	std::vector<int> ordre;
	for (int i = 0; i < (int)a.patrolPoints.size(); ++i) ordre.push_back(i);
	std::sort(ordre.begin(), ordre.end(), [&a](int i, int j) {
		return distance(a.position, a.patrolPoints[i]) < distance(a.position, a.patrolPoints[j]);
	});
	for (int i : ordre)
	{
		if (!vesA(a, a.patrolPoints[i], world)) continue;
		a.pointIndex = i;
		return true;
	}
	return false;
}

} // namespace

const GuardFSM::Config& GuardFSM::config()
{
	static const Config c = Config();
	return c;
}

const char* GuardFSM::nomEstat(StateFn estat)
{
	if (estat == patrulla)     return "Patrulla";
	if (estat == investiga)    return "Investiga";
	if (estat == persegueix)   return "Persegueix";
	if (estat == ataca)        return "Ataca";
	if (estat == retirada)     return "Retirada";
	if (estat == tornaALaRuta) return "TornaALaRuta";
	if (estat == abatut)       return "Abatut";
	return "-";
}

void GuardFSM::canviaEstat(Agent& a, StateFn nou)
{
	a.state = nou;
	a.stateTime = 0.0f;
	a.lostTimer = 0.0f;
	a.waitTimer = 0.0f;
	a.repathTimer = 0.0f; // l'estat calcula el seu cami al primer frame
	a.path.clear();
	a.pathIndex = -1;
	a.hasTarget = false;

	// Nomes avisa qui te l'enemic al davant.
	a.alerting = (nou == persegueix || nou == ataca);
	if (!a.alerting) a.targetId = -1;

	a.maxSpeed = (nou == persegueix || nou == retirada) ? config().velCorrer : a.walkSpeed;

	if (nou == patrulla)                      a.behavior = compPatrulla();
	else if (nou == ataca || nou == abatut)   atura(a);
	else                                      a.behavior = compCami();
}

// Fa la ruta. El moviment el porta PatrolBehavior; aqui nomes es vigila.
void GuardFSM::patrulla(Agent& a, float, const World& world)
{
	if (haCaigut(a)) return;
	if (haVistEnemic(a, world)) return;
	if (haSentitAvis(a, world)) return;
}

// Va on hi ha (o hi havia) un enemic i mira al voltant una estona.
void GuardFSM::investiga(Agent& a, float dt, const World& world)
{
	if (haCaigut(a)) return;
	if (haVistEnemic(a, world)) return;

	// Si el company segueix avisant i l'enemic s'ha mogut, va al punt nou.
	Vector2 avis;
	if (Perception::sentAvis(a, world, config().abastAvis * world.tileSize, avis) &&
	    distance(avis, a.lastKnownPos) > world.tileSize)
	{
		a.lastKnownPos = avis;
		a.stateTime = 0.0f;
		a.waitTimer = 0.0f;
		a.repathTimer = 0.0f;
	}

	if (a.waitTimer <= 0.0f) // encara hi va
	{
		a.repathTimer -= dt;
		if (a.repathTimer <= 0.0f)
		{
			a.repathTimer = config().repathLent;
			if (!vesA(a, a.lastKnownPos, world) || a.stateTime > config().tempsMaxim)
			{
				a.deafTimer = config().tempsSord; // no s'hi pot arribar: que no hi torni de seguida
				canviaEstat(a, tornaALaRuta);
				return;
			}
		}
		if (!haArribat(a, world)) return;
	}

	atura(a);
	a.waitTimer += dt;
	a.heading += 1.5f * dt; // mira al voltant
	if (a.waitTimer >= config().tempsVigila) canviaEstat(a, tornaALaRuta);
}

// Corre darrere l'enemic i avisa els companys.
void GuardFSM::persegueix(Agent& a, float dt, const World& world)
{
	if (haCaigut(a)) return;
	if (estaMalferit(a)) return;

	const Agent* e = Perception::perId(world, a.targetId);
	if (e == nullptr || !e->isPresent()) { canviaEstat(a, tornaALaRuta); return; }

	const float vista = config().abastVista * world.tileSize;
	if (!Perception::veu(a, *e, world, vista)) e = Perception::veuEnemic(a, world, vista); // potser en veu un altre
	if (e != nullptr)
	{
		apunta(a, *e);
		if (distance(a.position, e->position) < config().abastAtac * world.tileSize) { canviaEstat(a, ataca); return; }
	}
	else
	{
		a.lostTimer += dt;
		if (a.lostTimer >= config().tempsPerdut) { canviaEstat(a, investiga); return; }
	}

	a.repathTimer -= dt;
	if (a.repathTimer <= 0.0f)
	{
		a.repathTimer = config().repathRapid;
		vesA(a, a.lastKnownPos, world); // sense cami, PathFollowing hi va en linia recta
	}
	else if (e != nullptr && !a.path.empty())
	{
		a.path.back() = a.lastKnownPos; // entre dos A*, el final del cami segueix l'enemic
	}
}

// Aturat davant l'enemic, un cop cada `cadencia` segons.
void GuardFSM::ataca(Agent& a, float, const World& world)
{
	if (haCaigut(a)) return;
	if (estaMalferit(a)) return;

	const Agent* e = Perception::perId(world, a.targetId);
	if (e == nullptr || !e->isPresent()) { canviaEstat(a, tornaALaRuta); return; }
	if (!Perception::veu(a, *e, world, config().deixaAtac * world.tileSize)) { canviaEstat(a, persegueix); return; }

	apunta(a, *e);
	atura(a);
	a.heading = std::atan2(e->position.y - a.position.y, e->position.x - a.position.x);
	if (a.attackCooldown <= 0.0f)
	{
		a.hitTargetId = e->id; // la victima ho llegira en el seu update i es restara la vida
		a.attackCooldown = config().cadencia;
	}
}

// Fuig a la base i s'hi queda fins que s'ha curat.
void GuardFSM::retirada(Agent& a, float dt, const World& world)
{
	if (haCaigut(a)) return;
	if (a.health > config().vidaRecuperada * a.maxHealth) { canviaEstat(a, tornaALaRuta); return; }

	if (a.waitTimer <= 0.0f) // encara hi va
	{
		bool potArribar = a.stateTime <= config().tempsMaxim;
		a.repathTimer -= dt;
		if (potArribar && a.repathTimer <= 0.0f)
		{
			a.repathTimer = config().repathLent;
			potArribar = vesA(a, a.basePosition, world);
		}
		if (potArribar && !haArribat(a, world)) return;
		// Ha arribat, o la base es inaccessible: es cura on es.
	}

	atura(a);
	a.waitTimer += dt;
	a.health = std::min(a.maxHealth, a.health + config().curacio * dt);
}

// Torna al punt de la ruta que li queda mes a prop.
void GuardFSM::tornaALaRuta(Agent& a, float dt, const World& world)
{
	if (haCaigut(a)) return;
	if (haVistEnemic(a, world)) return;
	if (haSentitAvis(a, world)) return;

	a.repathTimer -= dt;
	if (a.repathTimer <= 0.0f)
	{
		a.repathTimer = config().repathLent;
		// El punt es tria un sol cop, en entrar; despres nomes es refa el cami.
		bool potArribar = a.path.empty() ? vesAlPuntMesProper(a, world)
		                                 : vesA(a, a.patrolPoints[a.pointIndex], world);
		if (!potArribar || a.stateTime > config().tempsMaxim) { canviaEstat(a, patrulla); return; }
	}
	if (haArribat(a, world)) canviaEstat(a, patrulla);
}

// Estat final. Agent::update no mou els agents sense vida, i aqui no hi ha res a fer.
void GuardFSM::abatut(Agent& a, float, const World&)
{
	a.health = 0.0f;
}
