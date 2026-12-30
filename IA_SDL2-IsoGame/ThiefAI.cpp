#include "ThiefAI.h"
#include "AgentMoves.h"
#include "PathFollowingBehavior.h"
#include "Perception.h"
#include "TacticalAStar.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

using namespace AgentMoves;
using ThiefAI::config;

namespace {

// --- Consultes ---------------------------------------------------------------------------

// El punt d'interes d'aquest tipus mes proper (dels tresors, nomes els que son al seu lloc), o -1.
int puntMesProper(const Agent& a, const World& world, PoiType tipus)
{
	int millor = -1;
	for (int i = 0; i < (int)world.pois.size(); ++i)
	{
		if (world.pois[i].type != tipus) continue;
		if (tipus == PoiType::Treasure && !ThiefAI::esAlSeuLloc(world, i)) continue;
		if (millor < 0 || distance(a.position, world.pois[i].position) < distance(a.position, world.pois[millor].position))
			millor = i;
	}
	return millor;
}

// Distancia al punt mes proper, en tant per u del costat del mapa (1 si no n'hi ha).
float distanciaA(const Agent& a, const World& world, PoiType tipus)
{
	const int i = puntMesProper(a, world, tipus);
	if (i < 0) return 1.0f;
	return distance(a.position, world.pois[i].position) / (float)(std::max(world.widthTiles, world.heightTiles) * world.tileSize);
}

// Distancia al guardia mes proper dels que recorda.
float distanciaGuardies(const Agent& a, const Vector2& p)
{
	float d = 1e9f;
	for (const SeenEnemy& e : a.seenEnemies) d = std::min(d, distance(p, e.position));
	return d;
}

bool tapat(const Agent& a, const World& world, const Vector2& p)
{
	for (const SeenEnemy& e : a.seenEnemies)
		if (PathFollowingBehavior::clearPath(world, e.position, p, 4.0f)) return false;
	return true;
}

// --- Dades de les consideracions (de 0 a 1) ------------------------------------------------

float perill(const Agent& a, const World&) { return a.danger; }
float vida(const Agent& a, const World&) { return a.health / a.maxHealth; }
float potRobar(const Agent& a, const World& w) { return a.carriedPoi < 0 && puntMesProper(a, w, PoiType::Treasure) >= 0 ? 1.0f : 0.0f; }
float potMarxar(const Agent& a, const World& w) { return 1.0f - potRobar(a, w); }
float llunTresor(const Agent& a, const World& w) { return distanciaA(a, w, PoiType::Treasure); }
float llunSortida(const Agent& a, const World& w) { return distanciaA(a, w, PoiType::Exit); }
float llunFont(const Agent& a, const World& w) { return distanciaA(a, w, PoiType::Heal); }

// --- Percepcio ---------------------------------------------------------------------------

void percep(Agent& a, float dt, const World& world)
{
	for (SeenEnemy& e : a.seenEnemies) e.age += dt;

	const float abast = config().abastVista * world.tileSize;
	float ara = 0.0f;
	for (const Agent& altre : world.agents)
	{
		if (altre.team == a.team || altre.team == Team::NONE || !Perception::veu(a, altre, world, abast)) continue;
		ara = std::max(ara, 1.0f - distance(a.position, altre.position) / abast);
		auto e = std::find_if(a.seenEnemies.begin(), a.seenEnemies.end(),
		                      [&altre](const SeenEnemy& s) { return s.id == altre.id; });
		if (e == a.seenEnemies.end()) a.seenEnemies.push_back({ altre.id, altre.position, 0.0f });
		else *e = { altre.id, altre.position, 0.0f };
	}
	a.danger = std::max(ara, a.danger * std::exp(-dt / config().baixadaPerill));
	a.seenEnemies.erase(std::remove_if(a.seenEnemies.begin(), a.seenEnemies.end(),
	                                   [](const SeenEnemy& s) { return s.age > config().tempsOblit; }),
	                    a.seenEnemies.end());

	a.maxSpeed = a.carriedPoi >= 0 ? config().velBoti : config().velLliure;
}

// --- Moviment ----------------------------------------------------------------------------

// A* tactic (AA3): pinta els guardies que recorda al SEU mapa d'influencia i els envolta.
bool vesEvitant(Agent& a, const Vector2& desti, const World& world)
{
	const float radi = config().radiRisc * world.tileSize;
	a.initInfluence(world);
	for (int y = 0; y < world.heightTiles && !a.seenEnemies.empty(); ++y)
		for (int x = 0; x < world.widthTiles; ++x)
			a.setInfluence(x, y, std::max(0.0f, 1.0f - distanciaGuardies(a, world.tileCenter(x, y)) / radi));

	TacticalAStarPathfinding tactic;
	tactic.setInfluenceSource(&a);
	tactic.setWeight(config().pesRisc);
	return vesA(a, desti, world, &tactic);
}

// Va fins al punt d'interes a.goalPoi. True quan hi es; llavors es queda aturat i waitTimer compta
// els segons que hi porta. Si no hi ha cap punt, o cap cami, descarta l'accio.
bool esAlPunt(Agent& a, float dt, const World& world)
{
	if (a.waitTimer <= 0.0f) // encara hi va
	{
		a.repathTimer -= dt;
		if (a.goalPoi < 0 || (a.repathTimer <= 0.0f && !vesEvitant(a, world.pois[a.goalPoi].position, world)))
		{
			atura(a);
			Utility::discard(a, config().tempsDescart);
			return false;
		}
		if (a.repathTimer <= 0.0f) a.repathTimer = config().repath;
		if (!haArribat(a, world)) return false;
	}
	atura(a);
	a.waitTimer += dt;
	return true;
}

// Comu a totes les accions: comenca de nou, i el cami es calcula al primer frame.
void entra(Agent& a, const World&)
{
	a.goalPoi = -1;
	a.waitTimer = 0.0f;
	a.repathTimer = 0.0f;
	a.path.clear();
	a.pathIndex = -1;
	a.hasTarget = false;
	a.behavior = compCami();
}

// --- Accions -----------------------------------------------------------------------------

void entraRoba(Agent& a, const World& world)
{
	entra(a, world);
	a.goalPoi = puntMesProper(a, world, PoiType::Treasure);
}

void roba(Agent& a, float dt, const World& world)
{
	if (a.goalPoi >= 0 && !ThiefAI::esAlSeuLloc(world, a.goalPoi)) { Utility::release(a); return; } // un altre lladre
	if (!esAlPunt(a, dt, world) || a.waitTimer < config().tempsRobar) return;
	a.carriedPoi = a.goalPoi;
	Utility::release(a);
}

void entraEscapa(Agent& a, const World& world)
{
	entra(a, world);
	a.goalPoi = puntMesProper(a, world, PoiType::Exit);
}

// Deixa el boti a la sortida. Si no queden tresors, marxa.
void escapa(Agent& a, float dt, const World& world)
{
	if (!esAlPunt(a, dt, world)) return;
	if (a.carriedPoi >= 0) a.deliveredPois.push_back(a.carriedPoi);
	a.carriedPoi = -1;
	a.escaped = puntMesProper(a, world, PoiType::Treasure) < 0;
	Utility::release(a);
}

// El guardia pot arribar abans que ell a algun punt del cami?
bool camiTallat(const Agent& a)
{
	float recorregut = 0.0f;
	Vector2 anterior = a.position;
	for (size_t i = (size_t)std::max(0, a.pathIndex); i < a.path.size(); ++i)
	{
		recorregut += distance(anterior, a.path[i]);
		anterior = a.path[i];
		if (distanciaGuardies(a, a.path[i]) < recorregut) return true;
	}
	return false;
}

struct Candidat { float valor; Vector2 on; };

// Tria on allunyar-se dels guardies i hi va.
void allunyat(Agent& a, const World& world)
{
	const float tile = (float)world.tileSize;
	const int r = (int)config().radiFuig;
	const Vector2 endavant(std::cos(a.heading), std::sin(a.heading));
	int ax, ay;
	world.worldToTile(a.position, ax, ay);
	std::vector<Candidat> candidats;
	for (int y = ay - r; y <= ay + r; y += 2)
		for (int x = ax - r; x <= ax + r; x += 2)
		{
			const Vector2 p = world.tileCenter(x, y);
			const float d = distance(a.position, p) / tile;
			if (!world.isWalkable(x, y) || d < config().minimFuig || d > config().radiFuig) continue;
			const float dGuardia = distanciaGuardies(a, p) / tile;
			int parets = 0; // caselles bloquejades al voltant: per no ficar-se en racons
			for (int j = -2; j <= 2; ++j)
				for (int i = -2; i <= 2; ++i)
					if (!world.isWalkable(x + i, y + j)) parets++;
			const Vector2 dir = (p - a.position).normalized();
			float valor = dGuardia - 0.5f * d - 0.15f * parets
			            + (dir.x * endavant.x + dir.y * endavant.y);  // millor no girar en rodo
			if (dGuardia < d) valor -= 100.0f; // el guardia hi arribaria abans
			candidats.push_back({ valor, p });
		}
	std::sort(candidats.begin(), candidats.end(), [](const Candidat& p, const Candidat& q) { return p.valor > q.valor; });

	// El millor punt amb un cami que cap guardia no li pugui tallar. Si no n'hi ha cap (acorralat),
	// el millor on es pugui arribar.
	int accessible = -1;
	for (int i = 0; i < (int)candidats.size() && i < 8; ++i)
	{
		if (!vesEvitant(a, candidats[i].on, world)) continue;
		if (!camiTallat(a)) return;
		if (accessible < 0) accessible = i;
	}
	if (accessible >= 0) vesEvitant(a, candidats[accessible].on, world);
	else atura(a);
}

void fuig(Agent& a, float dt, const World& world)
{
	a.repathTimer -= dt;
	if (a.repathTimer > 0.0f) return;
	a.repathTimer = config().repathFuig;
	allunyat(a, world);
}

// Va a una casella propera on no el veu cap dels guardies que recorda, i s'hi espera.
// Si no n'hi ha cap, s'allunya i ho torna a provar al cap d'una estona.
void amagat(Agent& a, float dt, const World& world)
{
	const float tile = (float)world.tileSize;
	if (a.hasTarget && distance(a.position, a.target) < 0.25f * tile) atura(a);

	a.repathTimer -= dt;
	if (a.repathTimer > 0.0f) return;
	a.repathTimer = config().repath;
	if (a.hasTarget && tapat(a, world, a.target)) return; // l'amagatall encara es bo

	const int r = (int)config().radiAmaga;
	int ax, ay;
	world.worldToTile(a.position, ax, ay);
	std::vector<Candidat> candidats;
	for (int y = ay - r; y <= ay + r; ++y)
		for (int x = ax - r; x <= ax + r; ++x)
		{
			const Vector2 p = world.tileCenter(x, y);
			const float d = distance(a.position, p);
			if (!world.isWalkable(x, y) || d > r * tile || distanciaGuardies(a, p) < d || !tapat(a, world, p)) continue;
			candidats.push_back({ 0.5f * distanciaGuardies(a, p) - d, p }); // a prop, i lluny d'ells
		}
	std::sort(candidats.begin(), candidats.end(), [](const Candidat& p, const Candidat& q) { return p.valor > q.valor; });
	for (int i = 0; i < (int)candidats.size() && i < 4; ++i)
		if (vesEvitant(a, candidats[i].on, world)) return;
	allunyat(a, world);
}

void entraCurat(Agent& a, const World& world)
{
	entra(a, world);
	a.goalPoi = puntMesProper(a, world, PoiType::Heal);
}

void curat(Agent& a, float dt, const World& world)
{
	if (esAlPunt(a, dt, world)) a.health = std::min(a.maxHealth, a.health + config().curacio * dt);
}

Utility::Brain creaCervell()
{
	typedef Utility::Curve C;
	const C siNo       = C::lineal(1.0f, 0.0f);
	const C aProp      = C::lineal(-0.5f, 1.0f);
	const C perillBaix = C::potencia(-1.0f, 2.0f, 1.0f, 0.0f);

	Utility::Brain b;
	b.perceive = percep;
	b.actions = {
		{ "Roba", 0.80f, { { "sense boti i queden tresors", potRobar, siNo },
		                   { "perill baix", perill, perillBaix },
		                   { "bona vida", vida, C::logistica(12.0f, 0.4f) },
		                   { "tresor a prop", llunTresor, aProp } }, entraRoba, roba, nullptr },
		{ "Escapa", 0.95f, { { "porta boti o no queden tresors", potMarxar, siNo },
		                     { "perill baix", perill, C::potencia(-0.7f, 2.0f, 1.0f, 0.0f) },
		                     { "sortida a prop", llunSortida, C::lineal(-0.3f, 1.0f) } }, entraEscapa, escapa, nullptr },
		{ "Fuig", 1.00f, { { "perill alt", perill, C::logistica(12.0f, 0.5f) } }, entra, fuig, perill },
		{ "Amaga't", 0.70f, { { "perill mitja", perill, C::campana(0.4f, 0.18f) } }, entra, amagat, nullptr },
		{ "Cura't", 1.00f, { { "poca vida", vida, C::potencia(1.0f, 1.5f, 0.0f, 1.0f) },
		                     { "perill baix", perill, perillBaix },
		                     { "font a prop", llunFont, aProp } }, entraCurat, curat, nullptr },
	};
	return b;
}

} // namespace

const ThiefAI::Config& ThiefAI::config()
{
	static const Config c = Config();
	return c;
}

const Utility::Brain& ThiefAI::cervell()
{
	static const Utility::Brain b = creaCervell();
	return b;
}

const char* ThiefAI::nomAccio(int accio)
{
	return accio >= 0 && accio < kNumAccions ? cervell().actions[accio].name : "-";
}

bool ThiefAI::esAlSeuLloc(const World& world, int poi)
{
	for (const Agent& a : world.agents)
	{
		if (a.carriedPoi == poi && a.isAlive()) return false;
		if (std::find(a.deliveredPois.begin(), a.deliveredPois.end(), poi) != a.deliveredPois.end()) return false;
	}
	return true;
}

ThiefAI::Escena ThiefAI::llegeixEscena(const std::string& patrolsPath)
{
	Escena escena;
	std::ifstream in(patrolsPath);
	std::string linia;
	while (std::getline(in, linia))
	{
		std::istringstream ss(linia.substr(0, linia.find('#')));
		std::string paraula;
		RedTeam::TilePoint p;
		if (!(ss >> paraula >> p.x >> p.y)) continue;
		if (paraula == "thief")         escena.lladres.push_back(p);
		else if (paraula == "treasure") escena.punts.push_back({ PoiType::Treasure, p });
		else if (paraula == "exit")     escena.punts.push_back({ PoiType::Exit, p });
		else if (paraula == "heal")     escena.punts.push_back({ PoiType::Heal, p });
	}
	return escena;
}

void ThiefAI::crea(World& world, const Escena& escena)
{
	for (const auto& punt : escena.punts)
		world.pois.push_back({ punt.first, puntLliure(world, world.tileCenter(punt.second.x, punt.second.y)) });
	for (const RedTeam::TilePoint& p : escena.lladres)
	{
		Agent a;
		a.team = Team::THIEF;
		a.brain = &cervell();
		a.position = puntLliure(world, world.tileCenter(p.x, p.y));
		world.agents.push_back(a);
	}
}
