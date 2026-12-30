#pragma once
#include <string>

// AA4 tasca 2: comprovacio de la Utility AI del lladre.
//
// `IsoGame.exe --utility-demo` comprova, sense finestra i de manera determinista:
//   - les quatre corbes de resposta en uns quants punts,
//   - les puntuacions i l'accio triada en onze situacions,
//   - quants canvis d'accio hi ha amb i sense inercia, amb dades sorolloses i en el mapa real,
//   - que nomes Fuig interromp el temps minim d'una accio,
//   - les accions: robar, treure el tresor, marxar, amagar-se, curar-se i descartar el que no es pot fer,
//   - que durant cada Agent::update no canvia cap altre agent ni el mon,
//   - el mapa aa4_thief.map sencer.
// Escriu resultsMd (la taula i la cronologia del mapa) i resultsCsv. Torna true si tot ha anat be.
bool runUtilityDemo(const std::string& resultsMd, const std::string& resultsCsv);
