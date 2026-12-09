#pragma once
#include <string>

// AA3 punto 3: demostracion de que el ejercito sale de la trampa en U.
//
// `IsoGame.exe --utrap-demo` simula, sin ventana, el mismo ejercito de main.cpp
// (20 agentes azules, mismas posiciones de salida) en aa3_utrap.map con un objetivo
// detras de la U, dos veces:
//   - AA1: flocking + Arrive (va en linea recta y se queda atascado).
//   - AA3: flocking + PathFollowing sobre el camino de A* calculado por el lider.
// Repite la prueba con un segundo objetivo detras de la U. Para cada caso mide cuantos agentes llegan,
// en cuanto tiempo, a que distancia se quedan y cuanto se dispersa la formacion.
//
// Escribe resultsMd (tabla para la memoria) y resultsCsv (centro del grupo y
// dispersion cada 0,5 s, para hacer graficas de la trayectoria).
bool runUTrapDemo(const std::string& resultsMd, const std::string& resultsCsv);
