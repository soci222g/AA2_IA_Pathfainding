#pragma once
#include "engine/Agent.hpp"

// AA4 tasca 1: maquina d'estats finits dels guardies, a l'estil "punter a funcio".
//
// L'estat es el punter Agent::state, que apunta a una de les set funcions d'aquest fitxer.
// Agent::update fa state(*this, dt, world) un cop per frame. Cada funcio primer mira les seves
// transicions, per ordre (guanya la primera que es compleix, i surt), i despres fa la feina
// de l'estat. L'unic lloc on canvia el punter es canviaEstat().
//
//   +----------+   veu enemic   +------------+  < 1 casella     +-------+
//   | PATRULLA |--------------->| PERSEGUEIX |----------------->| ATACA |
//   |          |                |            |<-----------------|       |
//   +----------+                +------------+  > 1,5 caselles  +-------+
//     ^     |                     ^   |   |                         |
//     |     | avis     veu enemic |   |   | vida < 30 %             | vida < 30 %
//     |     v                     |   |   v                         v
//     |   +-----------+           |   |  +----------------------------+
//     |   | INVESTIGA |-----------+   |  |          RETIRADA          |
//     |   |           |<--------------+  +----------------------------+
//     |   +-----------+  2 s sense veure'l            |
//     |     |       ^                                 | vida > 80 %
//     |     | 4 s   | avis                            v
//     |     v       |
//     |   +-------------------------------------------------+
//     +---|                 TORNA A LA RUTA                 |---> PERSEGUEIX (veu enemic)
//  arriba +-------------------------------------------------+
//  al punt      ^
//               +--- des de PERSEGUEIX o ATACA, quan l'enemic ha caigut
//
//   Des de qualsevol estat, vida <= 0 -> [ABATUT] (final: no en surt).
//
// Regles que es respecten:
//   - Un agent nomes es modifica a si mateix. Per pegar escriu el SEU hitTargetId; per avisar,
//     el SEU alerting i lastKnownPos. Els altres ho llegeixen en el seu propi update.
//   - Nomes avisa qui veu l'enemic (PERSEGUEIX i ATACA). Qui hi va perque l'han avisat no
//     torna a avisar: si no, dos guardies s'anirien avisant l'un a l'altre per sempre.
//   - Els comportaments de steering es comparteixen i no guarden res de cap agent.
namespace GuardFSM
{
	// Constants de l'IA. Distancies en caselles, temps en segons, vida en tant per u.
	struct Config
	{
		float abastVista     = 6.0f;
		float abastAvis      = 10.0f;
		float abastAtac      = 1.0f;   // PERSEGUEIX -> ATACA
		float deixaAtac      = 1.5f;   // ATACA -> PERSEGUEIX; mes gran que abastAtac per no anar i tornar
		float vidaRetirada   = 0.30f;
		float vidaRecuperada = 0.80f;
		float tempsPerdut    = 2.0f;   // sense veure l'objectiu -> INVESTIGA
		float tempsVigila    = 4.0f;   // mirant al punt d'INVESTIGA -> TORNA A LA RUTA
		float cadencia       = 1.0f;   // entre cop i cop
		float curacio        = 15.0f;  // punts de vida per segon, a la base
		float velCorrer      = 360.0f; // unitats/s (els blaus van a 400)
		float repathRapid    = 0.4f;   // A* perseguint un enemic que es mou
		float repathLent     = 2.0f;   // A* cap a un punt fix
		float tempsSord      = 5.0f;   // ignora avisos si no ha pogut arribar al punt
		float tempsMaxim     = 30.0f;  // limit per arribar a un punt: cap estat es queda penjat
	};
	const Config& config();

	// Els estats.
	void patrulla(Agent& a, float dt, const World& world);
	void investiga(Agent& a, float dt, const World& world);
	void persegueix(Agent& a, float dt, const World& world);
	void ataca(Agent& a, float dt, const World& world);
	void retirada(Agent& a, float dt, const World& world);
	void tornaALaRuta(Agent& a, float dt, const World& world);
	void abatut(Agent& a, float dt, const World& world);

	// Entra a l'estat `nou`: posa el punter, reinicia els temporitzadors i tria la velocitat
	// i el CompositeBehavior de l'estat.
	void canviaEstat(Agent& a, StateFn nou);

	// Nom per al log i les taules ("-" si no te FSM).
	const char* nomEstat(StateFn estat);
}
