#include "FsmDemo.h"
#include "ArmyBehaviors.h"
#include "AStar.h"
#include "DemoCheck.h"
#include "GuardFSM.h"
#include "Perception.h"
#include "RedTeam.h"
#include "engine/MapLoader.hpp"
#include "engine/World.hpp"
#include <cmath>
#include <functional>
#include <iostream>
#include <vector>

using namespace GuardFSM;

namespace {

const int   kCasella = 64;
const float kDt      = 1.0f / 60.0f;
const int   kMida    = 24; // els escenaris son mapes buits de 24x24

std::vector<DemoCheck::Fila> files;
long comprovats = 0;   // Agent::update vigilats
long violacions = 0;   // ... en que ha canviat alguna cosa que no era l'agent

void apuntaFila(const std::string& que, const std::string& escenari, const std::string& observat, float t, bool ok)
{
	files.push_back({ que, escenari, observat, t, ok });
}

bool igual(const Vector2& a, const Vector2& b) { return a.x == b.x && a.y == b.y; }

// Un escenari: el mon, el guio que mou l'enemic i el temps.
struct Partida
{
	World world = World(kMida, kMida, kCasella);
	std::string nom;
	std::function<void()> guio; // es crida abans de cada frame
	float t = 0.0f;

	explicit Partida(const std::string& nom) : nom(nom) {}

	Agent& ag(int i) { return world.agents[i]; }
	Vector2 pos(float x, float y) const { return Vector2(x * kCasella, y * kCasella); } // en caselles

	int afegeixGuardia(int x1, int y1, int x2, int y2)
	{
		RedTeam::Route r;
		r.guard = true;
		r.points = { { x1, y1 }, { x2, y2 } };
		RedTeam::spawn(world, { r }, nullptr);
		world.ensureAgentIds();
		return (int)world.agents.size() - 1;
	}

	// Enemic sense comportament: nomes el mou el guio.
	int afegeixBlau(const Vector2& p)
	{
		Agent a;
		a.team = Team::BLUE;
		a.position = p;
		world.agents.push_back(a);
		world.ensureAgentIds();
		return (int)world.agents.size() - 1;
	}

	void frame()
	{
		if (guio) guio();
		violacions += DemoCheck::updateVigilat(world, kDt);
		comprovats += (long)world.agents.size();
		t += kDt;
	}

	void corre(float segons) { for (int f = 0; f < (int)std::lround(segons / kDt); ++f) frame(); }

	// Avanca fins que el guardia `g` canvia d'estat i apunta si ha anat a `desti` havent estat
	// a l'estat anterior entre tMin i tMax segons.
	bool espera(int g, StateFn desti, float tMin, float tMax)
	{
		const StateFn origen = ag(g).state;
		float tEstat = 0.0f;
		while (ag(g).state == origen && tEstat <= tMax)
		{
			tEstat = ag(g).stateTime + kDt;
			frame();
		}
		const bool ok = ag(g).state == desti && tEstat >= tMin - kDt && tEstat <= tMax + kDt;
		apuntaFila(std::string(nomEstat(origen)) + " -> " + nomEstat(desti), nom,
		           ag(g).state == origen ? "cap canvi" : nomEstat(ag(g).state), tEstat, ok);
		return ok;
	}
};

const Vector2 kLluny(22.5f * kCasella, 22.5f * kCasella); // cantonada: ningu el veu des de la ruta

void escenarisDeTransicions()
{
	{
		Partida p("combat fins que l'enemic cau");
		int g = p.afegeixGuardia(4, 12, 10, 12), e = p.afegeixBlau(kLluny);
		p.corre(0.5f);
		p.ag(e).position = p.ag(g).position + p.pos(4, 0);
		p.espera(g, persegueix, 0.0f, 1.0f);
		p.espera(g, ataca, 0.3f, 3.0f);
		p.espera(g, tornaALaRuta, 4.0f, 4.1f); // 5 cops de 20 (a 0, 1, 2, 3 i 4 s)
		apuntaFila("un cop per segon", p.nom, "vida de l'enemic " + std::to_string((int)p.ag(e).health), 0.0f, p.ag(e).health == 0.0f);
		p.espera(g, patrulla, 0.0f, 5.0f);
	}
	{
		Partida p("perd el combat, fuig i es cura");
		int g = p.afegeixGuardia(4, 12, 10, 12), e = p.afegeixBlau(kLluny);
		p.corre(1.5f); // que s'allunyi de la base
		p.ag(e).position = p.ag(g).position + p.pos(0.8f, 0);
		canviaEstat(p.ag(g), ataca);
		p.ag(g).targetId = p.ag(e).id;
		p.guio = [&]() { if (p.ag(e).attackCooldown <= 0.0f) { p.ag(e).pendingHitId = p.ag(g).id; p.ag(e).attackCooldown = 0.5f; } };
		p.espera(g, retirada, 1.0f, 3.0f); // 4 cops: 100 -> 20
		p.guio = nullptr;
		p.ag(e).position = kLluny;
		p.espera(g, tornaALaRuta, 4.0f, 12.0f); // 60 punts a 15 per segon, i el cami
		Agent& a = p.ag(g);
		bool ok = distance(a.position, a.basePosition) < kCasella && a.health > 0.8f * a.maxHealth;
		apuntaFila("es cura a la base", p.nom, "vida " + std::to_string((int)a.health), 0.0f, ok);
	}
	{
		Partida p("l'enemic desapareix");
		int g = p.afegeixGuardia(4, 12, 10, 12), e = p.afegeixBlau(p.pos(9.5f, 12.5f));
		p.espera(g, persegueix, 0.0f, 1.0f);
		p.corre(0.2f);
		p.ag(e).position = kLluny;
		p.espera(g, investiga, 2.0f, 2.3f);
		p.espera(g, tornaALaRuta, 4.0f, 9.0f);
	}
	{
		Partida p("l'enemic reapareix");
		int g = p.afegeixGuardia(4, 12, 10, 12), e = p.afegeixBlau(kLluny);
		canviaEstat(p.ag(g), investiga);
		p.ag(g).lastKnownPos = p.pos(8.5f, 12.5f);
		p.corre(0.5f);
		p.ag(e).position = p.ag(g).position + p.pos(3, 0);
		p.espera(g, persegueix, 0.0f, 1.0f);
	}
	{
		Partida p("l'enemic dispara i es mante a 4 caselles");
		int g = p.afegeixGuardia(4, 12, 10, 12), e = p.afegeixBlau(p.pos(8.5f, 12.5f));
		p.guio = [&]() {
			p.ag(e).position = p.ag(g).position + p.pos(4, 0);
			if (p.ag(e).attackCooldown <= 0.0f) { p.ag(e).pendingHitId = p.ag(g).id; p.ag(e).attackCooldown = 0.3f; }
		};
		p.espera(g, persegueix, 0.0f, 1.0f);
		p.espera(g, retirada, 0.5f, 3.0f);
	}
	{
		Partida p("un altre mata l'enemic que persegueix");
		int g = p.afegeixGuardia(4, 12, 10, 12), e = p.afegeixBlau(p.pos(9.5f, 12.5f));
		p.espera(g, persegueix, 0.0f, 1.0f);
		p.corre(0.2f);
		p.ag(e).health = 0.0f;
		p.espera(g, tornaALaRuta, 0.0f, 0.3f);
	}
	{
		Partida p("l'enemic s'escapa del cos a cos");
		int g = p.afegeixGuardia(4, 12, 10, 12), e = p.afegeixBlau(p.pos(6.5f, 12.5f));
		p.espera(g, persegueix, 0.0f, 1.0f);
		p.espera(g, ataca, 0.0f, 2.0f);
		p.corre(0.5f);
		p.ag(e).position = p.ag(g).position + p.pos(3, 0);
		p.espera(g, persegueix, 0.0f, 0.6f);
	}
	{
		Partida p("un company avisa");
		int a = p.afegeixGuardia(12, 12, 12, 13), b = p.afegeixGuardia(4, 12, 4, 13), e = p.afegeixBlau(p.pos(17.0f, 12.5f));
		bool repetit = false; // qui hi va d'oida no ha de tornar a avisar
		p.guio = [&]() {
			p.ag(a).health = p.ag(e).health = 100.0f;
			if (p.ag(b).state == investiga && p.ag(b).alerting) repetit = true;
		};
		p.espera(b, investiga, 0.0f, 1.0f);
		p.corre(0.3f);
		apuntaFila("l'avis no es repeteix", p.nom, repetit ? "l'ha repetit" : "no l'ha repetit", 0.0f, !repetit);
	}
	{
		Partida p("de tornada, un company avisa");
		int a = p.afegeixGuardia(12, 12, 12, 13), b = p.afegeixGuardia(2, 4, 2, 5);
		p.afegeixBlau(p.pos(17.0f, 12.5f));
		(void)a;
		p.ag(b).position = p.pos(5.5f, 12.5f);
		canviaEstat(p.ag(b), tornaALaRuta);
		p.espera(b, investiga, 0.0f, 1.0f);
	}
	{
		Partida p("de tornada, veu un enemic");
		int g = p.afegeixGuardia(2, 4, 2, 5);
		p.ag(g).position = p.pos(12.5f, 12.5f);
		canviaEstat(p.ag(g), tornaALaRuta);
		int e = p.afegeixBlau(kLluny);
		p.corre(0.2f);
		p.ag(e).position = p.ag(g).position + p.pos(-4, 0);
		p.espera(g, persegueix, 0.0f, 1.0f);
	}
	// Des de cada estat, un cop mortal porta a Abatut i d'alli no se surt.
	bool final = true;
	const StateFn vius[] = { patrulla, investiga, persegueix, ataca, retirada, tornaALaRuta };
	for (StateFn estat : vius)
	{
		Partida p("cop mortal");
		int g = p.afegeixGuardia(4, 12, 10, 12), e = p.afegeixBlau(p.pos(5.2f, 12.5f)), botxi = p.afegeixBlau(kLluny);
		if (estat != ataca) p.ag(e).position = kLluny;
		p.ag(g).lastKnownPos = p.pos(12.5f, 12.5f);
		p.ag(g).basePosition = p.pos(12.5f, 12.5f);
		p.ag(g).patrolPoints = { p.pos(12.5f, 12.5f) };
		if (estat == retirada) p.ag(g).health = 25.0f;
		canviaEstat(p.ag(g), estat);
		p.ag(g).targetId = p.ag(e).id;
		p.corre(0.2f);
		p.ag(botxi).attackDamage = 1000.0f;
		p.ag(botxi).pendingHitId = p.ag(g).id;
		p.espera(g, abatut, 0.2f, 0.3f);
		const Vector2 on = p.ag(g).position;
		const float vidaEnemic = p.ag(e).health;
		p.ag(e).position = on + p.pos(0.8f, 0); // un enemic al costat ja no li fa res
		p.corre(1.0f);
		final = final && p.ag(g).state == abatut && igual(p.ag(g).position, on) && !p.ag(g).alerting && p.ag(e).health == vidaEnemic;
	}
	apuntaFila("Abatut es final: ni es mou, ni pega, ni avisa", "un enemic al costat", final ? "quiet" : "ha reaccionat", 0.0f, final);
}

// Cops: un sol frame, llegits un sol cop, sigui quin sigui l'ordre al vector.
void escenarisDeCops()
{
	for (int ordre = 0; ordre < 2; ++ordre)
	{
		Partida p(ordre == 0 ? "atacant abans al vector" : "victima abans al vector");
		int x = p.afegeixBlau(p.pos(5, 5)), y = p.afegeixBlau(p.pos(6, 5));
		int atacant = ordre == 0 ? x : y, victima = ordre == 0 ? y : x;
		p.ag(atacant).pendingHitId = p.ag(victima).id;
		p.corre(0.5f);
		apuntaFila("un cop es resta un sol cop", p.nom, "vida " + std::to_string((int)p.ag(victima).health), 0.0f,
		           p.ag(victima).health == 80.0f && p.ag(atacant).health == 100.0f);
	}
	{
		Partida p("tres atacants al mateix frame");
		int a = p.afegeixBlau(p.pos(5, 5)), v = p.afegeixBlau(p.pos(6, 5)), b = p.afegeixBlau(p.pos(7, 5)), c = p.afegeixBlau(p.pos(6, 6));
		for (int i : { a, b, c }) p.ag(i).pendingHitId = p.ag(v).id;
		p.corre(0.5f);
		apuntaFila("cops simultanis", p.nom, "vida " + std::to_string((int)p.ag(v).health), 0.0f, p.ag(v).health == 40.0f);
	}
	{
		Partida p("dos agents es peguen alhora");
		int a = p.afegeixBlau(p.pos(5, 5)), b = p.afegeixBlau(p.pos(6, 5));
		p.ag(a).pendingHitId = p.ag(b).id;
		p.ag(b).pendingHitId = p.ag(a).id;
		p.corre(0.5f);
		apuntaFila("cops mutus", p.nom, "vides " + std::to_string((int)p.ag(a).health) + " i " + std::to_string((int)p.ag(b).health),
		           0.0f, p.ag(a).health == 80.0f && p.ag(b).health == 80.0f);
	}
}

void escenarisDiversos(const ArmyBehaviors& army)
{
	{
		Partida p("enemic a 3 caselles, darrere d'un mur");
		int g = p.afegeixGuardia(6, 12, 6, 13);
		for (int y = 8; y <= 17; ++y) p.world.addObject(ObjectType::Column, 8, y);
		p.afegeixBlau(p.pos(9.5f, 12.5f));
		p.corre(3.0f);
		apuntaFila("el mur tapa la visio", p.nom, nomEstat(p.ag(g).state), 0.0f, p.ag(g).state == patrulla);
	}
	{
		Partida p("punt a investigar envoltat de murs");
		int g = p.afegeixGuardia(4, 12, 10, 12);
		for (int y = 17; y <= 19; ++y)
			for (int x = 17; x <= 19; ++x)
				if (x != 18 || y != 18) p.world.addObject(ObjectType::Column, x, y);
		canviaEstat(p.ag(g), investiga);
		p.ag(g).lastKnownPos = p.pos(18.5f, 18.5f);
		p.espera(g, tornaALaRuta, 0.0f, 0.1f);
		p.espera(g, patrulla, 0.0f, 5.0f);
	}
	{
		Partida p("agent sense FSM i sense vida");
		int b = p.afegeixBlau(p.pos(5.5f, 5.5f));
		p.ag(b).behavior = army.aa3;
		p.ag(b).target = p.pos(15.5f, 5.5f);
		p.ag(b).hasTarget = true;
		p.corre(0.5f);
		p.ag(b).health = 0.0f;
		const Vector2 on = p.ag(b).position;
		p.corre(0.5f);
		apuntaFila("un mort no es mou", p.nom, igual(p.ag(b).position, on) ? "quiet" : "s'ha mogut", 0.0f, igual(p.ag(b).position, on));
	}
}

// El mapa de la demo, amb World::update de veritat.
bool escenariDelMapa()
{
	const std::string mapPath = "data/maps/aa4_guards.map";
	MapData map;
	std::vector<RedTeam::Route> rutes;
	if (!loadMapFile(mapPath, map) || !RedTeam::loadPatrols(RedTeam::patrolsPathFor(mapPath), rutes) || rutes.empty())
	{
		std::cerr << "No s'ha pogut carregar " << mapPath << " o les seves rutes\n";
		return false;
	}
	World world(map.width, map.height, kCasella);
	for (const MapObjectSpec& o : map.objects) world.addObject(o.type, o.tileX, o.tileY, o.tileIndex);
	RedTeam::spawn(world, rutes, nullptr);
	const Vector2 centre = world.tileCenter(map.width / 2, map.height / 2);

	AStarPathfinding astar;
	bool accessible = true, lluny = true;
	for (const Agent& a : world.agents)
	{
		for (const Vector2& punt : a.patrolPoints) accessible = accessible && astar.findPath(centre, punt, world).found;
		lluny = lluny && a.state == patrulla && distance(a.position, centre) > (config().abastVista + 2.0f) * kCasella;
	}
	apuntaFila("rutes accessibles", "aa4_guards.map", accessible ? "totes" : "no totes", 0.0f, accessible);
	apuntaFila("ningu veu l'exercit en comencar", "aa4_guards.map", lluny ? "ningu" : "algu", 0.0f, lluny);

	// Un minut sense enemics: tots patrullen, i tots passen per tots els punts.
	std::vector<std::vector<bool>> visitat;
	for (const Agent& a : world.agents) visitat.push_back(std::vector<bool>(a.patrolPoints.size(), false));
	bool patrullen = true;
	for (int f = 0; f < 60 * 60; ++f)
	{
		world.update(kDt);
		for (size_t i = 0; i < world.agents.size(); ++i)
		{
			const Agent& a = world.agents[i];
			patrullen = patrullen && a.state == patrulla;
			for (size_t k = 0; k < a.patrolPoints.size(); ++k)
				if (distance(a.position, a.patrolPoints[k]) < 0.75f * kCasella) visitat[i][k] = true;
		}
	}
	for (const std::vector<bool>& v : visitat) for (bool b : v) patrullen = patrullen && b;
	apuntaFila("patrullen 60 s sense enemics", "aa4_guards.map", patrullen ? "si" : "no", 60.0f, patrullen);

	// Un blau que aguanta molt planta cara a la cantonada de dalt a la dreta: el primer guardia
	// que passa el veu i el del costat hi va quan sent l'avis.
	Agent blau;
	blau.team = Team::BLUE;
	blau.position = world.tileCenter(28, 8);
	blau.health = blau.maxHealth = 1000.0f;
	world.agents.push_back(blau);
	bool atacat = false, avisat = false;
	float t = 0.0f;
	for (; t < 40.0f && !(atacat && avisat); t += kDt)
	{
		world.update(kDt);
		for (const Agent& a : world.agents)
		{
			if (a.state == ataca) atacat = true;
			if (a.state == investiga) avisat = true;
		}
	}
	apuntaFila("un guardia ataca i un altre hi va per l'avis", "aa4_guards.map",
	           std::string(atacat ? "ataca" : "no ataca") + (avisat ? ", hi va" : ", no hi va"), t, atacat && avisat);
	return true;
}

} // namespace

bool runFsmDemo(const std::string& resultsMd, const std::string& resultsCsv)
{
	files.clear();
	comprovats = violacions = 0;

	AStarPathfinding fallback;
	ArmyBehaviors army = createArmyBehaviors(&fallback);
	escenarisDeTransicions();
	escenarisDeCops();
	escenarisDiversos(army);
	apuntaFila("cada agent nomes es modifica a si mateix", "tots els anteriors",
	           std::to_string(violacions) + " violacions en " + std::to_string(comprovats) + " updates", 0.0f,
	           violacions == 0 && comprovats > 0);
	const bool tot = escenariDelMapa();

	const bool taula = DemoCheck::escriu("## Maquina d'estats dels guardies (AA4, tasca 1)\n\n"
	                                     "Simulat a 60 FPS. Segons = temps que ha estat a l'estat d'origen abans de canviar.\n\n",
	                                     files, "", resultsMd, resultsCsv);
	return tot && taula;
}
