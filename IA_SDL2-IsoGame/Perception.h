#pragma once
#include "engine/Vector2.hpp"

class World;
class Agent;

// AA4 tasca 1: el que un agent pot saber del mon. Tot son consultes de nomes lectura:
// cap funcio modifica ni el mon ni els agents.
// Els punters que tornen nomes valen dins del mateix update (World::agents es un vector);
// per recordar un agent d'un frame a l'altre es guarda el seu id.
namespace Perception
{
	// `jo` veu `altre`: es viu, es a menys d'`abast` i no hi ha cap obstacle entremig.
	bool veu(const Agent& jo, const Agent& altre, const World& world, float abast);

	// L'enemic viu mes proper que `jo` veu, o nullptr. Enemic = d'un altre equip.
	const Agent* veuEnemic(const Agent& jo, const World& world, float abast);

	// Hi ha un company viu donant l'alerta a menys d'`abast`? Si n'hi ha, copia a `on` la
	// posicio de l'enemic que diu el mes proper. No cal veure'l: es un crit.
	bool sentAvis(const Agent& jo, const World& world, float abast, Vector2& on);

	// L'agent amb aquest id, o nullptr si no existeix.
	const Agent* perId(const World& world, int id);
}
