#include "FlagTour.h"
#include <algorithm>
#include <chrono>
#include <limits>

namespace FlagTour
{
	namespace
	{
		typedef std::chrono::steady_clock Clock;

		double msSince(Clock::time_point t0)
		{
			return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
		}
	}

	std::vector<Tile> collectFlags(World& world)
	{
		std::vector<Tile> flags;
		for (const WorldObject& obj : world.objects)
		{
			if (obj.type == ObjectType::TilesetTile && obj.tileIndex == 0)
			{
				world.setBlocked(obj.tileX, obj.tileY, false); // la bandera se puede pisar
				flags.push_back({ obj.tileX, obj.tileY });
			}
		}
		return flags;
	}

	DistanceMatrix buildDistanceMatrix(const Tile& start, const std::vector<Tile>& flags, const Tile& goal,
	                                   const World& world, Pathfinding& algorithm)
	{
		Clock::time_point t0 = Clock::now();

		DistanceMatrix m;
		m.points.push_back(start);
		m.points.insert(m.points.end(), flags.begin(), flags.end());
		m.points.push_back(goal);
		m.n = (int)m.points.size();
		m.cost.assign((size_t)m.n * m.n, std::numeric_limits<float>::infinity());
		m.paths.assign((size_t)m.n * m.n, std::vector<Vector2>());

		for (int i = 0; i < m.n; ++i)
		{
			m.cost[(size_t)i * m.n + i] = 0.0f;
			for (int j = i + 1; j < m.n; ++j)
			{
				// El grafo es no dirigido (mismo coste en ambos sentidos): basta la mitad.
				Pathfinding::PathResult r = algorithm.findPath(
					world.tileCenter(m.points[i].x, m.points[i].y),
					world.tileCenter(m.points[j].x, m.points[j].y), world);
				m.searches++;
				if (!r.found)
				{
					m.allReachable = false;
					continue;
				}
				m.cost[(size_t)i * m.n + j] = r.cost;
				m.cost[(size_t)j * m.n + i] = r.cost;
				m.paths[(size_t)i * m.n + j] = r.path;
				std::reverse(r.path.begin(), r.path.end());
				m.paths[(size_t)j * m.n + i] = r.path;
			}
		}
		m.timeMs = msSince(t0);
		return m;
	}

	float tourCost(const DistanceMatrix& m, const std::vector<int>& order)
	{
		float total = 0.0f;
		for (size_t i = 1; i < order.size(); ++i)
			total += m.at(order[i - 1], order[i]);
		return total;
	}

	TourResult solveBruteForce(const DistanceMatrix& m, double timeLimitMs)
	{
		Clock::time_point t0 = Clock::now();
		TourResult best;
		best.cost = std::numeric_limits<float>::infinity();

		const int K = m.n - 2;
		std::vector<int> perm;                 // banderas 1..K, en orden lexicografico inicial
		for (int i = 1; i <= K; ++i) perm.push_back(i);

		std::vector<int> bestPerm = perm;
		do
		{
			// Coste: origen -> perm[0] -> ... -> perm[K-1] -> destino.
			float c = 0.0f;
			int prev = 0;
			for (int f : perm)
			{
				c += m.at(prev, f);
				if (c >= best.cost) break;     // poda: ya no puede mejorar
				prev = f;
			}
			if (c < best.cost)
			{
				c += m.at(prev, m.n - 1);
				if (c < best.cost)
				{
					best.cost = c;
					bestPerm = perm;
				}
			}
			best.evaluated++;

			// Comprobar el reloj cada 4096 permutaciones (consultarlo siempre es caro).
			if (timeLimitMs > 0.0 && (best.evaluated & 4095) == 0 && msSince(t0) > timeLimitMs)
			{
				best.completed = false;
				break;
			}
		} while (std::next_permutation(perm.begin(), perm.end()));

		best.order.push_back(0);
		best.order.insert(best.order.end(), bestPerm.begin(), bestPerm.end());
		best.order.push_back(m.n - 1);
		best.cost = tourCost(m, best.order);
		best.timeMs = msSince(t0);
		return best;
	}

	TourResult solveNearestNeighbour(const DistanceMatrix& m)
	{
		Clock::time_point t0 = Clock::now();
		TourResult r;
		const int K = m.n - 2;
		std::vector<bool> visited(m.n, false);

		int cur = 0;
		r.order.push_back(0);
		for (int step = 0; step < K; ++step)
		{
			int next = -1;
			float bestC = std::numeric_limits<float>::infinity();
			for (int f = 1; f <= K; ++f)
			{
				if (!visited[f] && m.at(cur, f) < bestC)
				{
					bestC = m.at(cur, f);
					next = f;
				}
			}
			if (next == -1) // ninguna alcanzable: se anaden en cualquier orden (coste infinito)
				for (int f = 1; f <= K; ++f) if (!visited[f]) { next = f; break; }
			visited[next] = true;
			r.order.push_back(next);
			cur = next;
		}
		r.order.push_back(m.n - 1);
		r.cost = tourCost(m, r.order);
		r.evaluated = 1;
		r.timeMs = msSince(t0);
		return r;
	}

	TourResult improveTwoOpt(const DistanceMatrix& m, const TourResult& initial)
	{
		Clock::time_point t0 = Clock::now();
		TourResult r = initial;
		const int last = (int)r.order.size() - 1; // posiciones 0 y last (origen/destino) fijas

		bool improved = true;
		while (improved)
		{
			improved = false;
			for (int i = 1; i < last - 1; ++i)
			{
				for (int j = i + 1; j < last; ++j)
				{
					// Invertir el tramo [i, j]: cambian las aristas (i-1,i) y (j,j+1).
					int a = r.order[i - 1], b = r.order[i];
					int c = r.order[j], d = r.order[j + 1];
					float delta = (m.at(a, c) + m.at(b, d)) - (m.at(a, b) + m.at(c, d));
					if (delta < -1e-4f)
					{
						std::reverse(r.order.begin() + i, r.order.begin() + j + 1);
						improved = true;
					}
				}
			}
		}
		r.cost = tourCost(m, r.order);
		r.timeMs = initial.timeMs + msSince(t0); // tiempo total heuristica + mejora
		return r;
	}

	std::vector<Vector2> buildTourPath(const DistanceMatrix& m, const std::vector<int>& order)
	{
		std::vector<Vector2> out;
		for (size_t i = 1; i < order.size(); ++i)
		{
			const std::vector<Vector2>& seg = m.paths[(size_t)order[i - 1] * m.n + order[i]];
			// El primer punto de cada tramo es el ultimo del anterior: no repetirlo.
			size_t from = out.empty() ? 0 : 1;
			for (size_t k = from; k < seg.size(); ++k) out.push_back(seg[k]);
		}
		return out;
	}
}
