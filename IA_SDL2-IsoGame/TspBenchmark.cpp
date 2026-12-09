#include "TspBenchmark.h"
#include "FlagTour.h"
#include "AStar.h"
#include "engine/MapLoader.hpp"
#include "engine/World.hpp"
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>
#include <vector>

namespace {

const int      kTileSize        = 64;
const unsigned kSeed            = 2024;   // semilla fija: mismos conjuntos de banderas en cada ejecucion
const int      kTrialsPerK      = 10;     // conjuntos aleatorios por cada K
const int      kMaxK            = 20;     // K maximo para la heuristica
const double   kFrameBudgetMs   = 16.0;   // presupuesto de un frame a 60 FPS
const double   kBruteForceCapMs = 300.0;  // si la media de fuerza bruta supera esto, no se prueba un K mayor
const int      kMinSeparation   = 4;      // distancia minima (casillas) entre puntos de un mismo conjunto

struct Stat
{
	double min = std::numeric_limits<double>::infinity();
	double max = -std::numeric_limits<double>::infinity();
	double sum = 0.0;
	int    n = 0;
	void add(double v) { min = std::min(min, v); max = std::max(max, v); sum += v; ++n; }
	double mean() const { return n ? sum / n : 0.0; }
};

std::string fmt(const char* f, double v)
{
	char buf[64];
	std::snprintf(buf, sizeof(buf), f, v);
	return buf;
}

bool loadWorld(const char* path, World& world)
{
	MapData map;
	if (!loadMapFile(path, map)) return false;
	world = World(map.width, map.height, kTileSize);
	for (const MapObjectSpec& o : map.objects) world.addObject(o.type, o.tileX, o.tileY, o.tileIndex);
	return true;
}

FlagTour::Tile nearestWalkable(const World& world, int x, int y)
{
	for (int r = 0; r < std::max(world.widthTiles, world.heightTiles); ++r)
		for (int dy = -r; dy <= r; ++dy)
			for (int dx = -r; dx <= r; ++dx)
				if (std::max(std::abs(dx), std::abs(dy)) == r && world.isWalkable(x + dx, y + dy))
					return { x + dx, y + dy };
	return { x, y };
}

// Mide el tiempo medio de `solve` repitiendolo hasta acumular ~20 ms
// (con K pequeno una sola ejecucion tarda microsegundos y saldria 0).
template <typename F>
FlagTour::TourResult timed(F solve)
{
	FlagTour::TourResult r = solve();
	double total = r.timeMs;
	int reps = 1;
	while (total < 20.0 && reps < 100000)
	{
		total += solve().timeMs;
		++reps;
	}
	r.timeMs = total / reps;
	return r;
}

std::string orderToString(const FlagTour::DistanceMatrix& m, const std::vector<int>& order)
{
	std::ostringstream s;
	for (size_t i = 0; i < order.size(); ++i)
	{
		int idx = order[i];
		if (i) s << " -> ";
		if (idx == 0) s << "Origen";
		else if (idx == m.n - 1) s << "Destino";
		else s << "B" << idx << "(" << m.points[idx].x << "," << m.points[idx].y << ")";
	}
	return s.str();
}

} // namespace

bool runTspBenchmark(const std::string& resultsMd, const std::string& resultsCsv)
{
	std::ofstream md(resultsMd);
	std::ofstream csv(resultsCsv);
	csv << "k,prueba,metodo,tiempo_ms,coste,coste_optimo,ratio,permutaciones,tiempo_matriz_ms\n";
	std::ostringstream out;
	AStarPathfinding astar;

	// ---- 1. Caso real: aa3_flags.map ---------------------------------------------
	{
		World world;
		if (!loadWorld("data/maps/aa3_flags.map", world))
		{
			std::cerr << "No se pudo cargar data/maps/aa3_flags.map\n";
			return false;
		}
		std::vector<FlagTour::Tile> flags = FlagTour::collectFlags(world);
		// Mismo origen que el ejercito en main.cpp (centro del mapa) y destino en la esquina opuesta.
		FlagTour::Tile start = nearestWalkable(world, world.widthTiles / 2, world.heightTiles / 2);
		FlagTour::Tile goal  = nearestWalkable(world, world.widthTiles - 4, world.heightTiles - 4);
		FlagTour::DistanceMatrix m = FlagTour::buildDistanceMatrix(start, flags, goal, world, astar);

		FlagTour::TourResult bf = timed([&] { return FlagTour::solveBruteForce(m); });
		FlagTour::TourResult nn = timed([&] { return FlagTour::solveNearestNeighbour(m); });
		FlagTour::TourResult n2 = timed([&] { return FlagTour::improveTwoOpt(m, FlagTour::solveNearestNeighbour(m)); });

		out << "## aa3_flags.map - " << flags.size() << " banderas\n\n"
		    << "Origen (" << start.x << "," << start.y << "), destino (" << goal.x << "," << goal.y << "). "
		    << "Matriz de distancias: " << m.searches << " busquedas A* en " << fmt("%.3f", m.timeMs) << " ms"
		    << (m.allReachable ? "" : " (ATENCION: hay puntos sin camino)") << ".\n\n"
		    << "| Metodo | Tiempo (ms) | Coste | Ratio vs optimo | Orden |\n|---|---|---|---|---|\n";
		const FlagTour::TourResult* rs[] = { &bf, &nn, &n2 };
		const char* names[] = { "Fuerza bruta", "Vecino mas cercano", "Vecino mas cercano + 2-opt" };
		for (int i = 0; i < 3; ++i)
			out << "| " << names[i] << " | " << fmt("%.5f", rs[i]->timeMs) << " | " << fmt("%.2f", rs[i]->cost)
			    << " | " << fmt("%.3f", rs[i]->cost / bf.cost) << " | " << orderToString(m, rs[i]->order) << " |\n";
		out << "\n";
	}

	// ---- 2. Escalado segun K (aa3_open.map, banderas aleatorias) -------------------
	World world;
	if (!loadWorld("data/maps/aa3_open.map", world))
	{
		std::cerr << "No se pudo cargar data/maps/aa3_open.map\n";
		return false;
	}
	std::vector<FlagTour::Tile> walkable;
	for (int y = 0; y < world.heightTiles; ++y)
		for (int x = 0; x < world.widthTiles; ++x)
			if (world.isWalkable(x, y)) walkable.push_back({ x, y });

	std::mt19937 rng(kSeed);
	bool bruteForceEnabled = true;
	int firstKOverBudgetMean = -1, firstKOverBudgetMax = -1;

	out << "## Escalado segun K (aa3_open.map, " << kTrialsPerK << " conjuntos aleatorios por K, semilla " << kSeed << ")\n\n"
	    << "Tiempos solo del ordenado (la matriz A* es comun a todos los metodos y se muestra aparte). "
	    << "Ratio = coste del metodo / coste optimo (1.000 = optimo).\n\n"
	    << "| K | Permutaciones (K!) | Matriz A* media (ms) | Fuerza bruta media (ms) | Fuerza bruta max (ms) "
	    << "| Vecino media (ms) | Vecino ratio medio | Vecino ratio peor | Vecino optimo en | "
	    << "Vecino+2opt media (ms) | 2-opt ratio medio | 2-opt ratio peor | 2-opt optimo en |\n"
	    << "|---|---|---|---|---|---|---|---|---|---|---|---|---|\n";

	for (int K = 1; K <= kMaxK; ++K)
	{
		Stat matrixT, bfT, nnT, n2T, nnRatio, n2Ratio;
		int nnOptimal = 0, n2Optimal = 0;

		for (int t = 0; t < kTrialsPerK; ++t)
		{
			// K + 2 casillas distintas y separadas: origen, K banderas, destino.
			std::vector<FlagTour::Tile> pts;
			for (int attempt = 0; attempt < 100000 && (int)pts.size() < K + 2; ++attempt)
			{
				const FlagTour::Tile& c = walkable[rng() % walkable.size()];
				bool ok = true;
				for (const FlagTour::Tile& p : pts)
					if (std::max(std::abs(p.x - c.x), std::abs(p.y - c.y)) < kMinSeparation) { ok = false; break; }
				if (ok) pts.push_back(c);
			}
			std::vector<FlagTour::Tile> flags(pts.begin() + 1, pts.end() - 1);
			FlagTour::DistanceMatrix m = FlagTour::buildDistanceMatrix(pts.front(), flags, pts.back(), world, astar);
			matrixT.add(m.timeMs);

			FlagTour::TourResult nn = timed([&] { return FlagTour::solveNearestNeighbour(m); });
			FlagTour::TourResult n2 = timed([&] { return FlagTour::improveTwoOpt(m, FlagTour::solveNearestNeighbour(m)); });
			nnT.add(nn.timeMs);
			n2T.add(n2.timeMs);

			double optimal = -1.0;
			FlagTour::TourResult bf;
			if (bruteForceEnabled)
			{
				bf = timed([&] { return FlagTour::solveBruteForce(m); });
				bfT.add(bf.timeMs);
				optimal = bf.cost;
				nnRatio.add(nn.cost / optimal);
				n2Ratio.add(n2.cost / optimal);
				if (nn.cost <= optimal + 1e-3) nnOptimal++;
				if (n2.cost <= optimal + 1e-3) n2Optimal++;
				csv << K << ',' << t + 1 << ",fuerza_bruta," << fmt("%.6f", bf.timeMs) << ',' << fmt("%.3f", bf.cost) << ','
				    << fmt("%.3f", optimal) << ",1.000," << bf.evaluated << ',' << fmt("%.4f", m.timeMs) << '\n';
			}
			csv << K << ',' << t + 1 << ",vecino," << fmt("%.6f", nn.timeMs) << ',' << fmt("%.3f", nn.cost) << ','
			    << (optimal > 0 ? fmt("%.3f", optimal) : "") << ',' << (optimal > 0 ? fmt("%.3f", nn.cost / optimal) : "")
			    << ",1," << fmt("%.4f", m.timeMs) << '\n';
			csv << K << ',' << t + 1 << ",vecino_2opt," << fmt("%.6f", n2.timeMs) << ',' << fmt("%.3f", n2.cost) << ','
			    << (optimal > 0 ? fmt("%.3f", optimal) : "") << ',' << (optimal > 0 ? fmt("%.3f", n2.cost / optimal) : "")
			    << ",1," << fmt("%.4f", m.timeMs) << '\n';
		}

		double perms = 1.0;
		for (int i = 2; i <= K; ++i) perms *= i;
		const bool hasBf = bfT.n > 0;
		out << "| " << K << " | " << fmt("%.0f", perms) << " | " << fmt("%.3f", matrixT.mean())
		    << " | " << (hasBf ? fmt("%.4f", bfT.mean()) : "-") << " | " << (hasBf ? fmt("%.4f", bfT.max) : "-")
		    << " | " << fmt("%.5f", nnT.mean())
		    << " | " << (hasBf ? fmt("%.3f", nnRatio.mean()) : "-") << " | " << (hasBf ? fmt("%.3f", nnRatio.max) : "-")
		    << " | " << (hasBf ? std::to_string(nnOptimal) + "/" + std::to_string(kTrialsPerK) : "-")
		    << " | " << fmt("%.5f", n2T.mean())
		    << " | " << (hasBf ? fmt("%.3f", n2Ratio.mean()) : "-") << " | " << (hasBf ? fmt("%.3f", n2Ratio.max) : "-")
		    << " | " << (hasBf ? std::to_string(n2Optimal) + "/" + std::to_string(kTrialsPerK) : "-") << " |\n";
		std::cout << "K=" << K << " hecho" << (hasBf ? "" : " (sin fuerza bruta)") << "\n";

		if (hasBf)
		{
			if (firstKOverBudgetMean < 0 && bfT.mean() > kFrameBudgetMs) firstKOverBudgetMean = K;
			if (firstKOverBudgetMax < 0 && bfT.max > kFrameBudgetMs) firstKOverBudgetMax = K;
			if (bfT.mean() > kBruteForceCapMs) bruteForceEnabled = false; // K+1 tardaria ~(K+1) veces mas
		}
	}

	out << "\n**Limite de tiempo real (" << kFrameBudgetMs << " ms por frame):** ";
	if (firstKOverBudgetMean > 0)
		out << "la fuerza bruta supera los " << kFrameBudgetMs << " ms de media a partir de K = " << firstKOverBudgetMean
		    << " (en el peor caso, a partir de K = " << firstKOverBudgetMax << "). ";
	else
		out << "la fuerza bruta no llego a superar los " << kFrameBudgetMs << " ms en los K probados. ";
	out << "Los tiempos dependen de la maquina y de la configuracion (usad Release para la memoria).\n";

	md << out.str();
	std::cout << "\n" << out.str();
	return true;
}
