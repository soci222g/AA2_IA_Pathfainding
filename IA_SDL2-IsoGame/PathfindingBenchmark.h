#pragma once
#include <string>

// AA3 punto 1: comparativa de BFS, Dijkstra, Greedy y A*.
//
// Para cada mapa genera N parejas origen/destino (mismas para los 4 algoritmos,
// semilla fija -> reproducible), ejecuta cada algoritmo y calcula minimo, maximo
// y media de nodos explorados, tiempo de calculo y coste del camino.
//
// No usa SDL ni ventana: se ejecuta con `IsoGame.exe --benchmark`.
//   - resultsMd  : tablas en Markdown (una por mapa), listas para pegar en la memoria.
//   - resultsCsv : una fila por (mapa, pareja, algoritmo), para hacer graficas.
// Tambien imprime las tablas por consola. Devuelve false si algun mapa no se pudo cargar.
bool runAllPathfindingBenchmarks(const std::string& resultsMd, const std::string& resultsCsv);
