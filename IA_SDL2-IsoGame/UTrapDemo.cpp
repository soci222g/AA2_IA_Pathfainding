#include "UTrapDemo.h"
#include "ArmyBehaviors.h"
#include "PathFollowingBehavior.h"
#include "AStar.h"
#include "engine/MapLoader.hpp"
#include "engine/World.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <vector>

namespace {

const int   kTileSize    = 64;
const float kDt          = 1.0f / 60.0f; // paso fijo, como un juego a 60 FPS
const float kSimSeconds  = 40.0f;
const float kArriveTiles = 1.5f;         // "ha llegado" = a menos de 1,5 casillas del objetivo

std::string fmt(const char* f, double v)
{
	char buf[64];
	std::snprintf(buf, sizeof(buf), f, v);
	return buf;
}

void nearestWalkable(const World& world, int& x, int& y)
{
	if (world.isWalkable(x, y)) return;
	for (int r = 1; r < std::max(world.widthTiles, world.heightTiles); ++r)
		for (int dy = -r; dy <= r; ++dy)
			for (int dx = -r; dx <= r; ++dx)
				if (std::max(std::abs(dx), std::abs(dy)) == r && world.isWalkable(x + dx, y + dy))
				{
					x += dx; y += dy;
					return;
				}
}

// Mismo ejercito que main.cpp: rejilla 5x4 separada 4 casillas alrededor del centro.
void spawnArmy(World& world, CompositeBehavior* behavior)
{
	const int offsets[20][2] = { { -8, -8 },{ -4, -8 },{ 0, -8 },{ 4, -8 },{ 8, -8 },
		{ -8, -4 },{ -4, -4 },{ 0, -4 },{ 4, -4 },{ 8, -4 },
		{ -8,  0 },{ -4,  0 },{ 0,  0 },{ 4,  0 },{ 8,  0 },
		{ -8,  4 },{ -4,  4 },{ 0,  4 },{ 4,  4 },{ 8,  4 } };
	world.agents.clear();
	for (const auto& o : offsets)
	{
		int x = world.widthTiles / 2 + o[0], y = world.heightTiles / 2 + o[1];
		nearestWalkable(world, x, y);
		Agent a;
		a.position = world.tileCenter(x, y);
		a.behavior = behavior;
		a.team = Team::BLUE;
		world.agents.push_back(a);
	}
	world.agents[0].isLeader = true;
}

struct RunResult
{
	int    arrived = 0;              // agentes que llegaron a menos de kArriveTiles
	double firstArrival = -1.0;      // s
	double lastArrival = -1.0;       // s (cuando llego el ultimo de los que llegaron)
	double finalMeanDist = 0.0;      // casillas al objetivo al final
	double finalMaxDist = 0.0;
	double meanSpread = 0.0;         // distancia media al centro del grupo (casillas), media de la simulacion
	double maxSpread = 0.0;
	double minSeparation = std::numeric_limits<double>::infinity(); // casillas entre los dos agentes mas cercanos
	size_t pathLength = 0;           // waypoints del camino del lider (0 en AA1)
	double pathCost = 0.0;
	int    ownPaths = 0;             // agentes que tuvieron que calcular su propio camino para incorporarse
};

RunResult simulate(World& world, const ArmyBehaviors& army, bool pathFollowing, int gx, int gy,
                   const std::string& label, std::ostream& csv)
{
	RunResult res;
	spawnArmy(world, pathFollowing ? army.aa3 : army.aa1);
	const Vector2 goal = world.tileCenter(gx, gy);
	const float tile = (float)world.tileSize;

	for (Agent& a : world.agents) { a.target = goal; a.hasTarget = true; }

	AStarPathfinding astar;
	if (pathFollowing)
	{
		// El lider calcula el camino y se copia a todo el ejercito (igual que el clic en Game).
		Pathfinding::PathResult r = astar.findPath(world.agents[0].position, goal, world);
		res.pathLength = r.path.size();
		res.pathCost = r.cost;
		PathFollowingBehavior::assignPath(world, Team::BLUE, r.path);
	}
	const std::vector<Vector2> leaderPath = pathFollowing ? world.agents[0].path : std::vector<Vector2>();

	std::vector<double> arrivedAt(world.agents.size(), -1.0);
	std::vector<bool> ownPath(world.agents.size(), false);
	double spreadSum = 0.0;
	int frames = (int)std::lround(kSimSeconds / kDt);

	for (int f = 1; f <= frames; ++f)
	{
		world.update(kDt);
		const double t = f * kDt;

		Vector2 c(0.0f, 0.0f);
		for (const Agent& a : world.agents) c += a.position;
		c = c * (1.0f / world.agents.size());
		double spread = 0.0;
		for (size_t i = 0; i < world.agents.size(); ++i)
		{
			const Agent& a = world.agents[i];
			spread += distance(a.position, c) / tile;
			if (arrivedAt[i] < 0 && distance(a.position, goal) < kArriveTiles * tile) arrivedAt[i] = t;
			// Camino propio = su copia ya no acaba igual que la del lider (lo ha recalculado con A*).
			if (pathFollowing && !ownPath[i] && !a.path.empty() &&
			    (a.path.size() != leaderPath.size() || distance(a.path.front(), leaderPath.front()) > 1.0f))
				ownPath[i] = true;
			for (size_t j = i + 1; j < world.agents.size(); ++j)
				res.minSeparation = std::min(res.minSeparation, (double)(distance(a.position, world.agents[j].position) / tile));
		}
		spread /= world.agents.size();
		spreadSum += spread;
		res.maxSpread = std::max(res.maxSpread, spread);

		if (f % 30 == 0)
			csv << label << ',' << (pathFollowing ? "AA3_PathFollowing" : "AA1_Arrive") << ',' << fmt("%.1f", t) << ','
			    << fmt("%.2f", c.x / tile) << ',' << fmt("%.2f", c.y / tile) << ',' << fmt("%.3f", spread) << ','
			    << fmt("%.3f", distance(c, goal) / tile) << '\n';
	}

	res.meanSpread = spreadSum / frames;
	for (size_t i = 0; i < world.agents.size(); ++i)
	{
		double d = distance(world.agents[i].position, goal) / tile;
		res.finalMeanDist += d;
		res.finalMaxDist = std::max(res.finalMaxDist, d);
		if (arrivedAt[i] >= 0)
		{
			res.arrived++;
			if (res.firstArrival < 0 || arrivedAt[i] < res.firstArrival) res.firstArrival = arrivedAt[i];
			res.lastArrival = std::max(res.lastArrival, arrivedAt[i]);
		}
		if (ownPath[i]) res.ownPaths++;
	}
	res.finalMeanDist /= world.agents.size();
	return res;
}

} // namespace

bool runUTrapDemo(const std::string& resultsMd, const std::string& resultsCsv)
{
	MapData map;
	if (!loadMapFile("data/maps/aa3_utrap.map", map))
	{
		std::cerr << "No se pudo cargar data/maps/aa3_utrap.map\n";
		return false;
	}
	World world(map.width, map.height, kTileSize);
	for (const MapObjectSpec& o : map.objects) world.addObject(o.type, o.tileX, o.tileY, o.tileIndex);

	AStarPathfinding fallback;
	ArmyBehaviors army = createArmyBehaviors(&fallback);

	std::ofstream csv(resultsCsv);
	csv << "caso,modo,t_s,centro_x,centro_y,dispersion_casillas,dist_centro_objetivo_casillas\n";

	struct Case { const char* label; const char* desc; int gx, gy; };
	const Case cases[] = {
		{ "U_grande",  "U grande (objetivo detras del fondo, casilla 54,33)", 54, 33 },
		{ "U_grande_2", "U grande (objetivo detras del brazo sur, casilla 58,46)", 58, 46 },
	};

	std::ostringstream out;
	out << "## Trampa en U (aa3_utrap.map): AA1 (Arrive) vs AA3 (PathFollowing)\n\n"
	    << "20 agentes azules (mismas posiciones que main.cpp), " << kSimSeconds << " s simulados a 60 FPS. "
	    << "Llegar = acabar a menos de " << kArriveTiles << " casillas del objetivo. "
	    << "Dispersion = distancia media de los agentes al centro del grupo (casillas).\n\n"
	    << "| Caso | Modo | Llegan | Primero (s) | Ultimo (s) | Dist. media final (casillas) | Dist. max final | "
	    << "Dispersion media | Dispersion max | Separacion min | Camino lider (waypoints / coste) | Caminos propios |\n"
	    << "|---|---|---|---|---|---|---|---|---|---|---|---|\n";

	for (const Case& cs : cases)
	{
		int gx = cs.gx, gy = cs.gy;
		nearestWalkable(world, gx, gy);
		for (int mode = 0; mode < 2; ++mode)
		{
			const bool pf = (mode == 1);
			RunResult r = simulate(world, army, pf, gx, gy, cs.label, csv);
			out << "| " << cs.desc << " | " << (pf ? "AA3 PathFollowing" : "AA1 Arrive")
			    << " | " << r.arrived << "/20"
			    << " | " << (r.firstArrival >= 0 ? fmt("%.1f", r.firstArrival) : "-")
			    << " | " << (r.lastArrival >= 0 ? fmt("%.1f", r.lastArrival) : "-")
			    << " | " << fmt("%.1f", r.finalMeanDist) << " | " << fmt("%.1f", r.finalMaxDist)
			    << " | " << fmt("%.2f", r.meanSpread) << " | " << fmt("%.2f", r.maxSpread)
			    << " | " << fmt("%.2f", r.minSeparation)
			    << " | " << (pf ? std::to_string(r.pathLength) + " / " + fmt("%.1f", r.pathCost) : "-")
			    << " | " << (pf ? std::to_string(r.ownPaths) : "-") << " |\n";
		}
	}
	out << "\n";

	std::ofstream md(resultsMd);
	md << out.str();
	std::cout << out.str();
	return true;
}
