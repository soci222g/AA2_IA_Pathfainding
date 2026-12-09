#pragma once
#include <string>

// AA3 punto 2: medicion del ordenado de banderas (TSP) segun K.
//
// Se ejecuta con `IsoGame.exe --tsp-benchmark` (sin ventana) y:
//   1. Resuelve el caso real de aa3_flags.map (6 banderas) con fuerza bruta,
//      vecino mas cercano y vecino mas cercano + 2-opt.
//   2. Para K = 1, 2, 3, ... genera conjuntos de K banderas aleatorias (semilla fija)
//      en aa3_open.map y mide el tiempo de cada metodo (sin contar la matriz A*, que
//      es comun a todos) y el cociente coste aproximado / coste optimo.
//   3. Indica a partir de que K la fuerza bruta deja de caber en 16 ms (un frame a 60 FPS).
//
// Escribe resultsMd (tablas para la memoria) y resultsCsv (una fila por prueba).
bool runTspBenchmark(const std::string& resultsMd, const std::string& resultsCsv);
