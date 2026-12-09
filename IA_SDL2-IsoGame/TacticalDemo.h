#pragma once
#include <string>

// AA3 punto 4: medicion del pathfinding tactico y dinamico.
//
// `IsoGame.exe --tactic-demo` simula, sin ventana, el escenario de aa3_tactic.map:
// el ejercito azul de main.cpp (flocking + PathFollowing) va a un objetivo al otro
// lado de las patrullas rojas (aa3_tactic.patrols). Repite la misma partida con
// distintos w y con la replanificacion dinamica activada o desactivada, y mide:
//   - cuanto tarda en llegar,
//   - cuanto tiempo pasa el ejercito al alcance del enemigo (exposicion),
//   - la distancia minima a la que ha pasado de un enemigo,
//   - cuantas veces ha replanificado y por que.
// Escribe resultsMd (tabla para la memoria) y resultsCsv (evolucion cada 0,5 s).
bool runTacticalDemo(const std::string& resultsMd, const std::string& resultsCsv);
