#pragma once
#include <string>

// AA4 tasca 1: comprovacio de la maquina d'estats dels guardies.
//
// `IsoGame.exe --fsm-demo` munta, sense finestra, escenaris petits i deterministes on un guio
// mou l'enemic, i comprova:
//   - les 15 transicions de la taula de GuardFSM i l'entrada a Abatut des de cada estat,
//   - que un cop es resta exactament una vegada, vagi abans l'atacant o la victima al vector,
//   - que durant cada Agent::update no canvia cap altre agent ni cap casella del mon,
//   - que el mapa aa4_guards.map es jugable (rutes accessibles, ningu veu ningu en comencar).
// Escriu resultsMd (la taula) i resultsCsv. Torna true nomes si tot ha anat be.
bool runFsmDemo(const std::string& resultsMd, const std::string& resultsCsv);
