#pragma once
#include "RedTeam.h"
#include "UtilityAI.h"
#include "engine/World.hpp"
#include <string>
#include <utility>
#include <vector>

// AA4 tasca 2: el lladre. Decideix amb Utility AI (UtilityAI.h) entre cinc accions:
//
//   Accio    Pes   Consideracions (corba)
//   Roba     0,80  sense boti i queden tresors (lineal) - perill baix (potencia) -
//                  bona vida (logistica) - tresor a prop (lineal)
//   Escapa   0,95  porta boti o no queden tresors (lineal) - perill baix (potencia) - sortida a prop (lineal)
//   Fuig     1,00  perill alt (logistica); es l'accio d'emergencia
//   Amaga't  0,70  perill mitja (campana)
//   Cura't   1,00  poca vida (potencia) - perill baix (potencia) - font a prop (lineal)
//
// perill = 1 - distancia / 8 caselles, del guardia visible mes proper. Quan no en veu cap no
// desapareix de cop: baixa de manera exponencial.
//
// Regles del boti (el mon no es modifica mai):
//   - un tresor esta agafat si un lladre viu diu que el porta (Agent::carriedPoi) o si un lladre
//     te apuntat que ja l'ha tret (Agent::deliveredPois);
//   - per aixo, si el lladre cau, el tresor que portava torna a ser al seu lloc.
namespace ThiefAI
{
	// Constants de l'IA. Distancies en caselles, temps en segons.
	struct Config
	{
		float abastVista      = 8.0f;
		float baixadaPerill   = 6.0f;   // constant de temps de la memoria del perill
		float tempsOblit      = 6.0f;   // despres, oblida on era un guardia
		float tempsRobar      = 2.0f;   // aturat al tresor
		float curacio         = 20.0f;  // punts de vida per segon, a la font
		float velLliure       = 410.0f; // els guardies corren a 360
		float velBoti         = 340.0f;
		float repath          = 1.0f;   // A* cap a un punt fix (els guardies es mouen)
		float repathFuig      = 0.6f;   // cada quan torna a triar on fugir
		float radiFuig        = 10.0f;  // busca un punt entre minimFuig i radiFuig
		float minimFuig       = 4.0f;
		float radiAmaga       = 8.0f;
		float radiRisc        = 6.0f;   // al voltant d'un guardia, passar-hi costa mes (A* tactic)
		float pesRisc         = 4.0f;
		float tempsDescart    = 3.0f;   // no torna a provar una accio que no podia fer
	};
	const Config& config();

	// El cervell del lladre: les cinc accions amb els seus pesos i corbes.
	const Utility::Brain& cervell();

	// Nom i nombre d'accions, en el mateix ordre que Brain::actions.
	enum Accio { Roba, Escapa, Fuig, Amagat, Curat, kNumAccions };
	const char* nomAccio(int accio);

	// El tresor `poi` es al seu lloc? (Tambe el fa servir Game per dibuixar-lo.)
	bool esAlSeuLloc(const World& world, int poi);

	// Linies del fitxer .patrols, en caselles (les altres les llegeix RedTeam):
	//     thief x y | treasure x y | exit x y | heal x y
	struct Escena
	{
		std::vector<RedTeam::TilePoint> lladres;
		std::vector<std::pair<PoiType, RedTeam::TilePoint>> punts;
	};
	Escena llegeixEscena(const std::string& patrolsPath);

	// Afegeix al mon els punts d'interes i els lladres.
	void crea(World& world, const Escena& escena);
}
