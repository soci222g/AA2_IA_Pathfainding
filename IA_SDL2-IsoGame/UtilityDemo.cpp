#include "UtilityDemo.h"
#include "AStar.h"
#include "DemoCheck.h"
#include "GuardFSM.h"
#include "Perception.h"
#include "RedTeam.h"
#include "ThiefAI.h"
#include "engine/MapLoader.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <iostream>
#include <random>
#include <vector>

using namespace ThiefAI;

namespace {

const int   kCasella = 64;
const float kDt      = 1.0f / 60.0f;
const int   kMida    = 24; // els escenaris petits son mapes buits de 24x24

std::vector<DemoCheck::Fila> files;
long comprovats = 0, violacions = 0;

void apuntaFila(const std::string& que, const std::string& escenari, const std::string& observat, float t, bool ok)
{
	files.push_back({ que, escenari, observat, t, ok });
}

std::string xifres(const char* format, double a, double b = 0.0, double c = 0.0, double d = 0.0, double e = 0.0)
{
	char s[160];
	std::snprintf(s, sizeof(s), format, a, b, c, d, e);
	return s;
}

void frame(World& world, float dt = kDt)
{
	violacions += DemoCheck::updateVigilat(world, dt);
	comprovats += (long)world.agents.size();
}

// Avanca fins que es compleix `fet` o passen `maxim` segons. Torna els segons, o -1 si no ha passat.
float finsQue(World& world, float maxim, const std::function<bool()>& fet)
{
	for (int f = 0; f <= (int)(maxim / kDt); ++f)
	{
		if (fet()) return f * kDt;
		frame(world);
	}
	return -1.0f;
}

// --- Corbes ------------------------------------------------------------------------------

void provaCorbes()
{
	typedef Utility::Curve C;
	struct Cas { const char* nom; C corba; float esperat[5]; }; // a x = 0, 0,25, 0,5, 0,75 i 1
	const Cas casos[] = {
		{ "lineal: 1 - 0,5x",               C::lineal(-0.5f, 1.0f),                { 1.0f, 0.875f, 0.75f, 0.625f, 0.5f } },
		{ "potencia: 1 - x^2",              C::potencia(-1.0f, 2.0f, 1.0f, 0.0f),  { 1.0f, 0.9375f, 0.75f, 0.4375f, 0.0f } },
		{ "potencia: (1 - x)^1,5",          C::potencia(1.0f, 1.5f, 0.0f, 1.0f),   { 1.0f, 0.6495f, 0.3536f, 0.125f, 0.0f } },
		{ "logistica: k = 12, centre 0,5",  C::logistica(12.0f, 0.5f),             { 0.0025f, 0.0474f, 0.5f, 0.9526f, 0.9975f } },
		{ "campana: centre 0,4, ample 0,18", C::campana(0.4f, 0.18f),              { 0.0072f, 0.4994f, 0.7344f, 0.0228f, 0.0000f } },
		{ "sortida retallada: 2x - 0,5",    C::lineal(2.0f, -0.5f),                { 0.0f, 0.0f, 0.5f, 1.0f, 1.0f } },
	};
	for (const Cas& cas : casos)
	{
		float y[5];
		bool ok = true;
		for (int i = 0; i < 5; ++i)
		{
			y[i] = cas.corba.eval(0.25f * i);
			ok = ok && std::fabs(y[i] - cas.esperat[i]) < 0.0002f;
		}
		apuntaFila("corba", cas.nom, xifres("%.3f / %.3f / %.3f / %.3f / %.3f", y[0], y[1], y[2], y[3], y[4]), 0.0f, ok);
	}
}

// --- Situacions --------------------------------------------------------------------------

// Tresor i sortida a 0,4 del costat del mapa i font a 0,3, com a la taula del pla.
World mapaDeProva()
{
	World w(kMida, kMida, kCasella);
	w.pois.push_back({ PoiType::Treasure, Vector2(21.6f * kCasella, 12.0f * kCasella) });
	w.pois.push_back({ PoiType::Exit, Vector2(12.0f * kCasella, 2.4f * kCasella) });
	w.pois.push_back({ PoiType::Heal, Vector2(12.0f * kCasella, 19.2f * kCasella) });
	Agent a;
	a.team = Team::THIEF;
	a.brain = &cervell();
	a.position = Vector2(12.0f * kCasella, 12.0f * kCasella);
	w.agents.push_back(a);
	return w;
}

// Un guardia sense comportament, a `caselles` a l'esquerra del lladre.
void posaGuardia(World& w, float caselles)
{
	Agent g;
	g.team = Team::RED;
	g.position = w.agents[0].position - Vector2(caselles * kCasella, 0.0f);
	w.agents.push_back(g);
}

void provaSituacions()
{
	struct Cas { const char* nom; float vida; bool boti; bool queden; float guardia; Accio tria; float esperat[kNumAccions]; };
	const Cas casos[] = {
		{ "comenca la partida, cap guardia a la vista",  100, false, true, 0, Roba,   { 0.74f, 0.00f, 0.00f, 0.01f, 0.00f } },
		{ "veu un guardia a 5 caselles",                 100, false, true, 5, Amagat, { 0.68f, 0.00f, 0.18f, 0.69f, 0.00f } },
		{ "guardia a 2 caselles",                        100, false, true, 2, Fuig,   { 0.42f, 0.00f, 0.95f, 0.02f, 0.00f } },
		{ "porta el boti, cap guardia",                  100, true, true, 0, Escapa,  { 0.00f, 0.90f, 0.00f, 0.01f, 0.00f } },
		{ "porta el boti i veu un guardia a 5 caselles", 100, true, true, 5, Escapa,  { 0.00f, 0.86f, 0.18f, 0.69f, 0.00f } },
		{ "porta el boti i te un guardia a 2 caselles",  100, true, true, 2, Fuig,    { 0.00f, 0.66f, 0.95f, 0.02f, 0.00f } },
		{ "vida al 35 %, cap guardia",                   35, false, true, 0, Curat,   { 0.35f, 0.00f, 0.00f, 0.01f, 0.61f } },
		{ "vida al 35 %, guardia a 2 caselles",          35, false, true, 2, Fuig,    { 0.16f, 0.00f, 0.95f, 0.02f, 0.30f } },
		{ "vida al 60 %, cap guardia",                   60, false, true, 0, Roba,    { 0.70f, 0.00f, 0.00f, 0.01f, 0.33f } },
		{ "vida al 35 % amb el boti",                    35, true, true, 0, Escapa,   { 0.00f, 0.90f, 0.00f, 0.01f, 0.61f } },
		{ "no queden tresors",                           100, false, false, 0, Escapa, { 0.00f, 0.90f, 0.00f, 0.01f, 0.00f } },
	};
	for (const Cas& cas : casos)
	{
		World w = mapaDeProva();
		w.agents[0].health = cas.vida;
		if (cas.boti) w.agents[0].carriedPoi = 0;
		if (!cas.queden) w.agents[0].deliveredPois.push_back(0);
		if (cas.guardia > 0.0f) posaGuardia(w, cas.guardia);
		frame(w);
		const Agent& a = w.agents[0];
		bool ok = a.action == cas.tria;
		for (int i = 0; i < kNumAccions; ++i) ok = ok && std::fabs(a.scores[i] - cas.esperat[i]) < 0.01f;
		apuntaFila("tria " + std::string(nomAccio(cas.tria)), cas.nom,
		           std::string(nomAccio(a.action)) + xifres(" (%.2f / %.2f / %.2f / %.2f / %.2f)", a.scores[0], a.scores[1],
		                                                    a.scores[2], a.scores[3], a.scores[4]), 0.0f, ok);
	}
}

// --- Inercia -----------------------------------------------------------------------------

// Les mateixes accions i puntuacions, pero sense percebre ni moure's: les dades les posa la prova.
Utility::Brain cervellQuiet()
{
	Utility::Brain b = cervell();
	b.perceive = nullptr;
	for (Utility::Action& a : b.actions)
	{
		a.enter = [](Agent&, const World&) {};
		a.execute = [](Agent&, float, const World&) {};
	}
	return b;
}

// Soroll aproximadament normal. (std::normal_distribution dona valors diferents a cada compilador.)
float soroll(std::mt19937& rng, float sigma)
{
	float suma = -6.0f;
	for (int i = 0; i < 12; ++i) suma += (float)(rng() / 4294967296.0);
	return sigma * suma;
}

// 30 s decidint cada 0,2 s amb una dada que oscil-la al voltant del valor on dues accions empaten.
int canvisAmbSoroll(const Utility::Brain& b, bool ambVida, float empat, unsigned llavor)
{
	std::mt19937 rng(llavor);
	World w = mapaDeProva();
	Agent& a = w.agents[0];
	a.brain = &b;
	int canvis = 0;
	for (int i = 0; i < 150; ++i)
	{
		const float v = std::max(0.0f, std::min(1.0f, empat + 0.05f * std::sin(0.2f * i) + soroll(rng, 0.03f)));
		if (ambVida) a.health = v * a.maxHealth;
		else         a.danger = v;
		const int abans = a.action;
		Utility::think(a, 0.2f, w);
		if (abans >= 0 && a.action != abans) canvis++;
	}
	return canvis;
}

void provaInercia()
{
	const Utility::Brain amb = cervellQuiet();
	Utility::Brain sense = amb;
	sense.inertia = false;

	struct Cas { const char* nom; bool ambVida; Accio rival; float des, fins; };
	const Cas casos[] = { { "Roba i Amaga't gairebe empatades", false, Amagat, 0.0f, 0.4f },
	                      { "Roba i Cura't gairebe empatades", true, Curat, 0.3f, 1.0f } };
	for (const Cas& cas : casos)
	{
		World w = mapaDeProva();
		Agent& a = w.agents[0];
		float empat = cas.des, millor = 1e9f;
		for (int i = 0; i < 1000; ++i)
		{
			const float x = cas.des + (cas.fins - cas.des) * i / 1000.0f;
			if (cas.ambVida) a.health = x * a.maxHealth;
			else             a.danger = x;
			const float d = std::fabs(Utility::score(amb.actions[Roba], a, w) - Utility::score(amb.actions[cas.rival], a, w));
			if (d < millor) { millor = d; empat = x; }
		}
		int nSense = 0, nAmb = 0;
		for (unsigned s = 0; s < 100; ++s)
		{
			nSense += canvisAmbSoroll(sense, cas.ambVida, empat, s);
			nAmb += canvisAmbSoroll(amb, cas.ambVida, empat, s);
		}
		apuntaFila("la inercia evita canvis (100 proves de 30 s amb soroll)", cas.nom,
		           xifres("%.1f canvis sense, %.1f amb inercia", nSense / 100.0, nAmb / 100.0), 0.0f, nAmb * 3 < nSense);
	}

	// Quant triga a canviar una accio acabada de comencar quan una altra passa a puntuar molt mes.
	struct Pas { const char* que; const char* nom; float perill; bool boti; bool acaba; Accio desti; float tMin, tMax; };
	const float falta = amb.minActionTime - 0.5f;  // el que queda del temps minim a mig segon
	const Pas passos[] = {
		{ "Fuig interromp el temps minim",            "perill 0,75 a mig segon",             0.75f, false, false, Fuig, 0.0f, 0.25f },
		{ "Fuig s'espera si el perill no passa de 0,7", "perill 0,65 a mig segon",           0.65f, false, false, Fuig, falta - 0.05f, falta + 0.25f },
		{ "les altres no l'interrompen",              "te el boti a mig segon",              0.0f, true, false, Escapa, falta - 0.05f, falta + 0.25f },
		{ "una accio acabada no fa esperar",          "te el boti a mig segon i ho diu",     0.0f, true, true, Escapa, 0.0f, 0.02f },
	};
	for (const Pas& pas : passos)
	{
		World w = mapaDeProva();
		Agent& a = w.agents[0];
		a.brain = &amb;
		finsQue(w, 0.5f, []() { return false; });
		const bool robant = a.action == Roba;
		a.danger = pas.perill;
		if (pas.boti) a.carriedPoi = 0;
		if (pas.acaba) Utility::release(a);
		const float t = finsQue(w, amb.minActionTime + 1.0f, [&]() { return a.action != Roba; });
		apuntaFila(pas.que, pas.nom, nomAccio(a.action), t, robant && a.action == pas.desti && t >= pas.tMin && t <= pas.tMax);
	}
}

// --- Accions -----------------------------------------------------------------------------

void provaAccions()
{
	{
		World w = mapaDeProva();
		Agent& a = w.agents[0];
		float tArriba = finsQue(w, 10.0f, [&]() { return a.waitTimer > 0.0f; });
		float t = finsQue(w, 10.0f, [&]() { return a.carriedPoi == 0; });
		apuntaFila("agafa el tresor en 2 s", "sense guardies", a.carriedPoi == 0 ? "el porta" : "no el porta", t,
		           tArriba > 0.0f && std::fabs(t - config().tempsRobar) < 0.1f && !esAlSeuLloc(w, 0));
		frame(w);
		const bool mesLent = a.maxSpeed == config().velBoti && config().velBoti < GuardFSM::config().velCorrer &&
		                     config().velLliure > GuardFSM::config().velCorrer;
		apuntaFila("mes rapid que els guardies, i amb boti mes lent", "sense guardies",
		           xifres("%.0f lliure, %.0f amb boti, %.0f els guardies", config().velLliure, a.maxSpeed, GuardFSM::config().velCorrer),
		           0.0f, mesLent);
		t = finsQue(w, 10.0f, [&]() { return a.escaped; });
		apuntaFila("treu l'ultim tresor i marxa", "sense guardies", a.escaped ? "ha marxat" : "encara hi es", t,
		           a.escaped && a.deliveredPois == std::vector<int>{ 0 } && a.carriedPoi < 0 && !esAlSeuLloc(w, 0));
		const Vector2 on = a.position;
		posaGuardia(w, 1.0f);
		finsQue(w, 0.5f, []() { return false; });
		const bool vist = Perception::veuEnemic(w.agents[1], w, 6.0f * kCasella) != nullptr;
		apuntaFila("un cop fora ni es veu ni es mou", "un guardia a la sortida", vist ? "el veu" : "no el veu", 0.0f,
		           !vist && distance(w.agents[0].position, on) == 0.0f);
	}
	{
		World w = mapaDeProva();
		w.agents[0].carriedPoi = 0;
		posaGuardia(w, 10.0f);
		frame(w);
		const bool agafat = !esAlSeuLloc(w, 0);
		w.agents[1].attackDamage = 1000.0f;
		w.agents[1].pendingHitId = w.agents[0].id;
		frame(w);
		frame(w);
		apuntaFila("si el lladre cau, el tresor torna al seu lloc", "un cop mortal amb el boti",
		           esAlSeuLloc(w, 0) ? "hi es" : "no hi es", 0.0f, agafat && !w.agents[0].isAlive() && esAlSeuLloc(w, 0));
	}
	{
		World w = mapaDeProva();
		Agent& a = w.agents[0];
		a.health = 20.0f;
		const float t = finsQue(w, 15.0f, [&]() { return a.action == Roba; });
		apuntaFila("es cura a la font i torna a robar", "vida al 20 %", xifres("vida %.0f", a.health), t, t > 0.0f && a.health > 40.0f);
	}
	{
		World w = mapaDeProva();
		for (int y = 11; y <= 13; ++y) w.addObject(ObjectType::Column, 13, y);
		posaGuardia(w, 4.5f);
		const Agent& a = w.agents[0];
		const float t = finsQue(w, 4.0f, [&]() { return !Perception::veu(w.agents[1], a, w, kMida * kCasella); });
		apuntaFila("s'amaga darrere d'un mur", "guardia quiet a 4,5 caselles", t < 0.0f ? "a la vista" : "tapat", t, t > 0.0f && a.action == Amagat);
	}
	{
		World w = mapaDeProva();
		for (int y = 11; y <= 13; ++y)
			for (int x = 20; x <= 22; ++x)
				if (x != 21 || y != 12) w.addObject(ObjectType::Column, x, y);
		int intents = 0;
		float abans = 0.0f;
		for (int f = 0; f < 600; ++f)
		{
			frame(w);
			if (w.agents[0].discardTimer > abans) intents++;
			abans = w.agents[0].discardTimer;
		}
		apuntaFila("una accio impossible es descarta una estona", "tresor envoltat de murs, 10 s",
		           std::to_string(intents) + " intents", 0.0f, intents >= 2 && intents <= 4);
	}
}

// --- El mapa -----------------------------------------------------------------------------

struct Resum
{
	float segons = 0.0f, primerTresor = -1.0f;
	int canvis = 0, tresors = 0, cops = 0;
	bool fetes[kNumAccions] = {};
	bool perseguit = false, viu = true, marxa = false;
	std::string cronologia;
};

bool carregaMapa(World& world)
{
	const std::string mapPath = "data/maps/aa4_thief.map";
	MapData map;
	std::vector<RedTeam::Route> rutes;
	const Escena escena = llegeixEscena(RedTeam::patrolsPathFor(mapPath));
	if (!loadMapFile(mapPath, map) || !RedTeam::loadPatrols(RedTeam::patrolsPathFor(mapPath), rutes) || escena.lladres.empty())
	{
		std::cerr << "No s'ha pogut carregar " << mapPath << " o el seu .patrols\n";
		return false;
	}
	world = World(map.width, map.height, kCasella);
	for (const MapObjectSpec& o : map.objects) world.addObject(o.type, o.tileX, o.tileY, o.tileIndex);
	crea(world, escena);
	RedTeam::spawn(world, rutes, nullptr);
	world.ensureAgentIds();
	return true;
}

// Com a molt 4 minuts, o fins que el lladre marxa o cau.
Resum corre(World world, const Utility::Brain& b, float dt, bool vigila)
{
	Resum r;
	world.agents[0].brain = &b;
	int accio = -1;
	float vida = world.agents[0].health;
	size_t trets = 0;
	auto anota = [&](const std::string& que) {
		const Agent& a = world.agents[0];
		r.cronologia += xifres("| %.1f | ", r.segons) + que + xifres(" | %.0f | %.2f | %.0f |\n", a.health, a.danger, (double)a.deliveredPois.size());
	};
	while (r.segons < 240.0f && world.agents[0].isPresent())
	{
		if (vigila) frame(world, dt);
		else        world.update(dt);
		r.segons += dt;
		const Agent& a = world.agents[0];
		if (a.action != accio)
		{
			if (accio >= 0) r.canvis++;
			r.fetes[a.action] = true;
			anota(std::string(nomAccio(accio)) + " -> " + nomAccio(a.action) + (a.carriedPoi >= 0 ? " (porta boti)" : ""));
			accio = a.action;
		}
		if (a.health < vida) { r.cops++; anota("rep un cop"); }
		vida = a.health;
		if (a.deliveredPois.size() > trets)
		{
			if (trets == 0) r.primerTresor = r.segons;
			trets = a.deliveredPois.size();
			anota("treu un tresor");
		}
		for (const Agent& g : world.agents)
			if (g.state == GuardFSM::persegueix && g.targetId == a.id) r.perseguit = true;
	}
	r.tresors = (int)trets;
	r.viu = world.agents[0].isAlive();
	r.marxa = world.agents[0].escaped;
	anota(r.marxa ? "marxa" : r.viu ? "fi de la prova" : "cau");
	return r;
}

bool provaMapa(std::string& cronologia)
{
	const char* nom = "aa4_thief.map";
	World world;
	if (!carregaMapa(world)) return false;

	AStarPathfinding astar;
	bool accessible = true, lluny = true;
	for (const PointOfInterest& p : world.pois) accessible = accessible && astar.findPath(world.agents[0].position, p.position, world).found;
	for (size_t i = 1; i < world.agents.size(); ++i)
	{
		for (const Vector2& p : world.agents[i].patrolPoints) accessible = accessible && astar.findPath(world.agents[0].position, p, world).found;
		lluny = lluny && !Perception::veu(world.agents[i], world.agents[0], world, GuardFSM::config().abastVista * kCasella);
	}
	apuntaFila("tots els punts i les rutes son accessibles", nom, accessible ? "tots" : "no tots", 0.0f, accessible);
	apuntaFila("cap guardia veu el lladre en comencar", nom, lluny ? "cap" : "algun", 0.0f, lluny);

	cronologia = "\n### Una partida a aa4_thief.map, a 60 FPS\n\n| Segons | Que fa el lladre | Vida | Perill | Tresors trets |\n|---|---|---|---|---|\n" +
	             corre(world, cervell(), kDt, true).cronologia;

	// Cada pas de temps (i cada compilador) dona una partida diferent: es miren 20 partides, i s'hi
	// demana el que ha de passar normalment, no el que passa en una de concreta.
	Utility::Brain sense = cervell();
	sense.inertia = false;
	const int partides = 20;
	float segonsSense = 0.0f, segonsAmb = 0.0f;
	int canvisSense = 0, canvisAmb = 0, fetes[kNumAccions] = {}, totes = 0;
	int ambTresor = 0, tresors = 0, perseguit = 0, cops = 0, tocat = 0, caigut = 0;
	for (int i = 0; i < partides; ++i)
	{
		const float dt = 1.0f / (30.0f + 6.0f * i);
		const Resum p = corre(world, sense, dt, false), r = corre(world, cervell(), dt, false);
		segonsSense += p.segons;
		canvisSense += p.canvis;
		segonsAmb += r.segons;
		canvisAmb += r.canvis;
		int n = 0;
		for (int k = 0; k < kNumAccions; ++k) if (r.fetes[k]) { fetes[k]++; n++; }
		if (n == kNumAccions) totes++;
		if (r.primerTresor > 0.0f && r.primerTresor < 120.0f) ambTresor++;
		tresors += r.tresors;
		if (r.perseguit) perseguit++;
		cops += r.cops;
		if (r.cops > 0 && r.segons > 60.0f) tocat++;
		if (!r.viu) caigut++;
	}
	const char* nom20 = "aa4_thief.map, 20 partides de 30 a 144 FPS";
	const double senseMin = 60.0 * canvisSense / segonsSense, ambMin = 60.0 * canvisAmb / segonsAmb;
	apuntaFila("la inercia evita canvis al joc real", nom20,
	           xifres("%.1f canvis per minut sense, %.1f amb inercia", senseMin, ambMin), 0.0f, ambMin < 0.9 * senseMin);
	apuntaFila("fa les cinc accions", nom20,
	           xifres("Roba %.0f, Escapa %.0f, Fuig %.0f, Amaga't %.0f, Cura't %.0f", fetes[0], fetes[1], fetes[2], fetes[3], fetes[4]) +
	           "; totes cinc " + std::to_string(totes), 0.0f, *std::min_element(fetes, fetes + kNumAccions) >= partides / 3);
	apuntaFila("treu un tresor en menys de 2 minuts", nom20,
	           xifres("%.0f partides; %.1f tresors de mitjana", ambTresor, (double)tresors / partides), 0.0f, ambTresor > partides / 2);
	apuntaFila("els guardies el persegueixen", nom20, std::to_string(perseguit) + " partides", 0.0f, perseguit > partides / 2);
	apuntaFila("ni intocable ni una victima facil", nom20,
	           xifres("%.1f cops de mitjana; cau en %.0f partides", (double)cops / partides, caigut), segonsAmb / partides,
	           tocat > partides / 2 && caigut < partides / 2);

	// Els altres mapes: ni lladre ni punts d'interes, i cap agent amb Utility AI.
	bool iguals = true;
	for (const char* altre : { "aa3_flags", "aa3_maze", "aa3_open", "aa3_tactic", "aa3_utrap", "aa4_guards" })
	{
		const std::string patrols = std::string("data/maps/") + altre + ".patrols";
		const Escena escena = llegeixEscena(patrols);
		World w(64, 64, kCasella);
		std::vector<RedTeam::Route> rutes;
		RedTeam::loadPatrols(patrols, rutes);
		crea(w, escena);
		RedTeam::spawn(w, rutes, nullptr);
		iguals = iguals && w.pois.empty();
		for (const Agent& a : w.agents) iguals = iguals && a.brain == nullptr && a.team == Team::RED;
	}
	apuntaFila("cap agent amb Utility AI ni punts d'interes", "els altres sis mapes", iguals ? "cap" : "algun", 0.0f, iguals);
	return true;
}

} // namespace

bool runUtilityDemo(const std::string& resultsMd, const std::string& resultsCsv)
{
	files.clear();
	comprovats = violacions = 0;

	provaCorbes();
	provaSituacions();
	provaInercia();
	provaAccions();
	std::string cronologia;
	const bool mapa = provaMapa(cronologia);
	apuntaFila("cada agent nomes es modifica a si mateix", "tots els anteriors",
	           std::to_string(violacions) + " violacions en " + std::to_string(comprovats) + " updates", 0.0f,
	           violacions == 0 && comprovats > 0);

	const bool taula = DemoCheck::escriu("## Utility AI del lladre (AA4, tasca 2)\n\n"
	                                     "Simulat a 60 FPS si no es diu una altra cosa. Les corbes es miren a x = 0 / 0,25 / 0,5 / 0,75 / 1. Les "
	                                     "puntuacions van en l'ordre Roba / Escapa / Fuig / Amaga't / Cura't.\n\n",
	                                     files, cronologia, resultsMd, resultsCsv);
	return mapa && taula;
}
