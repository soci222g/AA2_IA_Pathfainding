#pragma once
#include <string>
#include <vector>

class World;

// AA4: el que comparteixen les proves sense finestra (--fsm-demo i --utility-demo).
namespace DemoCheck
{
	struct Fila { std::string que, escenari, observat; float t; bool ok; };

	// Escriu la taula (per pantalla i a resultsMd), seguida d'`extra`, i el resultsCsv.
	// Torna true si totes les files son correctes.
	bool escriu(const std::string& capcalera, const std::vector<Fila>& files, const std::string& extra,
	            const std::string& resultsMd, const std::string& resultsCsv);

	// El mateix que World::update, pero mirant que cada agent nomes es modifiqui a si mateix.
	// Torna quants Agent::update han canviat alguna altra cosa (un altre agent o el mon).
	int updateVigilat(World& world, float dt);
}
