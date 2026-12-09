#pragma once
#include <vector>
#include "engine/World.hpp"
#include "engine/Vector2.hpp"
#include "Pathfinding.h"

// AA3 punto 2: multiples objetivos (TSP con origen y destino fijos).
//
// El ejercito sale de `start`, tiene que pasar por K banderas (en cualquier orden)
// y acabar en `goal`. Pasos:
//   1. buildDistanceMatrix: matriz (K+2)x(K+2) de costes reales con A*
//      (indice 0 = origen, 1..K = banderas, K+1 = destino final). Es simetrica,
//      asi que solo se calcula la mitad de los pares; tambien guarda los caminos.
//   2. Ordenar las banderas:
//      - solveBruteForce: prueba las K! permutaciones -> orden optimo.
//      - solveNearestNeighbour: heuristica greedy O(K^2) -> orden aproximado.
//      - improveTwoOpt: mejora local opcional del orden heuristico.
//   3. buildTourPath: concatena los caminos A* en el orden elegido.
//
// No usa SDL: lo usan tanto Game (tecla T/Y) como el benchmark (--tsp-benchmark).
namespace FlagTour
{
	struct Tile { int x; int y; };

	// Las banderas del mapa son objetos TilesetTile con tileIndex 0 ("tile 0 x y").
	// World::addObject bloquea su casilla, asi que A* no podria llegar a ellas:
	// esta funcion las desbloquea (el objeto se sigue dibujando) y devuelve sus casillas.
	std::vector<Tile> collectFlags(World& world);

	struct DistanceMatrix
	{
		int n = 0;                                 // K + 2 puntos
		std::vector<Tile> points;                  // 0 = origen, 1..K = banderas, n-1 = destino
		std::vector<float> cost;                   // n*n, coste A* (infinito si no hay camino)
		std::vector<std::vector<Vector2>> paths;   // n*n, camino i -> j en coordenadas de mundo
		bool allReachable = true;
		int  searches = 0;                         // llamadas a A* realizadas
		double timeMs = 0.0;                       // tiempo de construir la matriz

		float at(int i, int j) const { return cost[(size_t)i * n + j]; }
	};

	DistanceMatrix buildDistanceMatrix(const Tile& start, const std::vector<Tile>& flags, const Tile& goal,
	                                   const World& world, Pathfinding& algorithm);

	struct TourResult
	{
		std::vector<int> order;     // indices de la matriz, de 0 (origen) a n-1 (destino)
		float  cost = 0.0f;         // coste total del recorrido
		double timeMs = 0.0;        // tiempo de ordenar (sin contar la matriz)
		long long evaluated = 0;    // permutaciones evaluadas (fuerza bruta)
		bool   completed = true;    // false si la fuerza bruta se corto por tiempo
	};

	// Coste de un orden completo (0 ... n-1).
	float tourCost(const DistanceMatrix& m, const std::vector<int>& order);

	// Fuerza bruta: K! permutaciones de las banderas con origen y destino fijos.
	// timeLimitMs <= 0 -> sin limite. Si se supera, devuelve el mejor encontrado
	// hasta entonces con completed = false.
	TourResult solveBruteForce(const DistanceMatrix& m, double timeLimitMs = 0.0);

	// Vecino mas cercano: desde el origen, ir siempre a la bandera no visitada mas barata.
	TourResult solveNearestNeighbour(const DistanceMatrix& m);

	// Mejora 2-opt (invierte tramos mientras reduzca el coste). Mantiene origen y destino.
	TourResult improveTwoOpt(const DistanceMatrix& m, const TourResult& initial);

	// Camino completo (coordenadas de mundo) concatenando los tramos A* del orden.
	std::vector<Vector2> buildTourPath(const DistanceMatrix& m, const std::vector<int>& order);
}
