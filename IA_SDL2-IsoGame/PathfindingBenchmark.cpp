#include "PathfindingBenchmark.h"
#include "Pathfinding.h"
#include "BFS.h"
#include "Dijkstra.h"
#include "GreedyBest-FirstSearch.h"
#include "AStar.h"
#include "engine/MapLoader.hpp"
#include "engine/World.hpp"
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <random>
#include <sstream>
#include <vector>

namespace {

const int      kPairs        = 20;    // parejas origen/destino por mapa (lo pide el enunciado)
const unsigned kSeed         = 1234;  // semilla fija: mismas parejas en cada ejecucion
const int      kRepeats      = 50;    // cada busqueda se repite y se promedia el tiempo (un mapa 64x64 tarda microsegundos)
const int      kMinDistance  = 10;    // distancia minima (en casillas) entre origen y destino
const int      kTileSize     = 64;

struct Stat
{
	double min = std::numeric_limits<double>::infinity();
	double max = -std::numeric_limits<double>::infinity();
	double sum = 0.0;
	int    n   = 0;
	void add(double v) { min = std::min(min, v); max = std::max(max, v); sum += v; ++n; }
	double mean() const { return n ? sum / n : 0.0; }
};

struct AlgoStats
{
	std::string name;
	Stat nodes, timeMs, cost, overheadPct; // overheadPct: sobrecoste respecto al optimo (Dijkstra)
	int solved = 0;
};

struct Pair { int sx, sy, gx, gy; };

std::string baseName(const std::string& path)
{
	size_t p = path.find_last_of("/\\");
	return p == std::string::npos ? path : path.substr(p + 1);
}

// Parejas aleatorias entre casillas caminables, descartando las que no tienen camino
// (en el laberinto puede haber zonas aisladas) y las demasiado cercanas.
std::vector<Pair> makePairs(const World& world, int count, unsigned seed)
{
	std::vector<std::pair<int, int>> walkable;
	for (int y = 0; y < world.heightTiles; ++y)
		for (int x = 0; x < world.widthTiles; ++x)
			if (world.isWalkable(x, y)) walkable.push_back({ x, y });

	std::vector<Pair> pairs;
	if (walkable.size() < 2) return pairs;

	BFSPathfinding bfs;
	std::mt19937 rng(seed); // mt19937 es determinista entre plataformas (no usamos distribuciones de <random>)
	for (int attempt = 0; attempt < 200000 && (int)pairs.size() < count; ++attempt)
	{
		const auto& a = walkable[rng() % walkable.size()];
		const auto& b = walkable[rng() % walkable.size()];
		if (std::max(std::abs(a.first - b.first), std::abs(a.second - b.second)) < kMinDistance) continue;
		if (!bfs.findPath(world.tileCenter(a.first, a.second), world.tileCenter(b.first, b.second), world).found) continue;
		pairs.push_back({ a.first, a.second, b.first, b.second });
	}
	return pairs;
}

std::string fmt(const char* f, double v)
{
	char buf[64];
	std::snprintf(buf, sizeof(buf), f, v);
	return buf;
}

} // namespace

bool runAllPathfindingBenchmarks(const std::string& resultsMd, const std::string& resultsCsv)
{
	const char* maps[] = { "data/maps/aa3_open.map", "data/maps/aa3_maze.map", "data/maps/aa3_utrap.map" };

	std::ofstream md(resultsMd);
	std::ofstream csv(resultsCsv);
	csv << "mapa,pareja,sx,sy,gx,gy,algoritmo,encontrado,nodos,tiempo_ms,coste,pasos\n";
	bool ok = true;

	for (const char* mapPath : maps)
	{
		MapData map;
		if (!loadMapFile(mapPath, map))
		{
			std::cerr << "No se pudo cargar el mapa " << mapPath << "\n";
			ok = false;
			continue;
		}
		World world(map.width, map.height, kTileSize);
		for (const MapObjectSpec& o : map.objects) world.addObject(o.type, o.tileX, o.tileY, o.tileIndex);

		std::vector<Pair> pairs = makePairs(world, kPairs, kSeed);

		// Orden fijo: el indice 1 (Dijkstra) es la referencia de coste optimo.
		std::vector<std::unique_ptr<Pathfinding>> algos;
		algos.push_back(std::make_unique<BFSPathfinding>());
		algos.push_back(std::make_unique<DijkstraPathfinding>());
		algos.push_back(std::make_unique<GreedyPathfinding>());
		algos.push_back(std::make_unique<AStarPathfinding>());
		std::vector<AlgoStats> stats(algos.size());
		stats[0].name = "BFS"; stats[1].name = "Dijkstra"; stats[2].name = "Greedy Best-First"; stats[3].name = "A*";

		for (size_t p = 0; p < pairs.size(); ++p)
		{
			const Pair& pr = pairs[p];
			Vector2 s = world.tileCenter(pr.sx, pr.sy);
			Vector2 g = world.tileCenter(pr.gx, pr.gy);
			std::vector<Pathfinding::PathResult> results(algos.size());
			std::vector<double> avgTime(algos.size(), 0.0);

			for (size_t a = 0; a < algos.size(); ++a)
			{
				double total = 0.0;
				for (int r = 0; r < kRepeats; ++r)
				{
					results[a] = algos[a]->findPath(s, g, world);
					total += results[a].time;
				}
				avgTime[a] = total / kRepeats;
			}
			const double optimal = results[1].cost;
			for (size_t a = 0; a < algos.size(); ++a)
			{
				const Pathfinding::PathResult& r = results[a];
				if (r.found)
				{
					stats[a].solved++;
					stats[a].nodes.add(r.exploredNodes);
					stats[a].timeMs.add(avgTime[a]);
					stats[a].cost.add(r.cost);
					if (optimal > 0.0) stats[a].overheadPct.add((r.cost - optimal) / optimal * 100.0);
				}
				csv << baseName(mapPath) << ',' << p + 1 << ',' << pr.sx << ',' << pr.sy << ',' << pr.gx << ',' << pr.gy << ','
				    << stats[a].name << ',' << (r.found ? 1 : 0) << ',' << r.exploredNodes << ','
				    << fmt("%.5f", avgTime[a]) << ',' << fmt("%.3f", r.cost) << ',' << r.path.size() << '\n';
			}
		}

		std::ostringstream t;
		t << "## " << baseName(mapPath) << " (" << map.width << "x" << map.height << ") - " << pairs.size()
		  << " parejas origen/destino, semilla " << kSeed << ", tiempo promediado sobre " << kRepeats << " ejecuciones\n\n"
		  << "| Algoritmo | Nodos min | Nodos max | Nodos media | Tiempo min (ms) | Tiempo max (ms) | Tiempo media (ms) "
		  << "| Coste min | Coste max | Coste media | Sobrecoste medio vs optimo | Resueltas |\n"
		  << "|---|---|---|---|---|---|---|---|---|---|---|---|\n";
		for (const AlgoStats& a : stats)
		{
			t << "| " << a.name
			  << " | " << fmt("%.0f", a.nodes.min) << " | " << fmt("%.0f", a.nodes.max) << " | " << fmt("%.1f", a.nodes.mean())
			  << " | " << fmt("%.4f", a.timeMs.min) << " | " << fmt("%.4f", a.timeMs.max) << " | " << fmt("%.4f", a.timeMs.mean())
			  << " | " << fmt("%.2f", a.cost.min) << " | " << fmt("%.2f", a.cost.max) << " | " << fmt("%.2f", a.cost.mean())
			  << " | " << fmt("%.2f", a.overheadPct.mean()) << " % | " << a.solved << "/" << pairs.size() << " |\n";
		}
		t << "\n";
		md << t.str();
		std::cout << t.str();
	}
	return ok;
}
