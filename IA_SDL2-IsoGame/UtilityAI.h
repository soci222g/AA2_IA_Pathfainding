#pragma once
#include <vector>

class Agent;
class World;

// AA4 tasca 2: motor general d'Utility AI. No sap res del lladre: les seves accions son a ThiefAI.
//
//   perceive -> puntua cada accio -> aplica la inercia -> executa la que guanya
//
// Puntuacio d'una accio = pes * producte de les consideracions. Cada consideracio passa una dada
// de 0 a 1 per una corba de resposta. Com que multiplicar molts valors < 1 baixa el resultat, el
// producte es compensa segons quantes n'hi ha.
//
// Inercia (perque no canvii cada dos per tres quan dues accions puntuen quasi igual):
//   - l'accio actual compta un 50 % mes,
//   - i es mante com a minim 2 segons. Nomes l'accio d'emergencia ho pot interrompre.
//
// El Brain es de nomes lectura: tot el que canvia es a Agent, i nomes l'escriu el mateix agent.
namespace Utility
{
	// Corba de resposta: de x (0..1) a y (0..1; el que en surt es retalla).
	struct Curve
	{
		enum class Type { Lineal, Potencia, Logistica, Campana };
		Type type;
		float m, k, b, c;

		float eval(float x) const;

		static Curve lineal(float m, float b)                      { return { Type::Lineal, m, 1.0f, b, 0.0f }; }     // m*x + b
		static Curve potencia(float m, float k, float b, float c)  { return { Type::Potencia, m, k, b, c }; }         // m*|x - c|^k + b
		static Curve logistica(float k, float c)                   { return { Type::Logistica, 1.0f, k, 0.0f, c }; }  // 1 / (1 + e^(-k*(x - c)))
		static Curve campana(float c, float k)                     { return { Type::Campana, 1.0f, k, 0.0f, c }; }    // e^(-((x - c)/k)^2)
	};

	typedef float (*InputFn)(const Agent&, const World&);
	typedef void (*EnterFn)(Agent&, const World&);
	typedef void (*UpdateFn)(Agent&, float, const World&);

	struct Consideration
	{
		const char* name;
		InputFn input;
		Curve curve;
	};

	struct Action
	{
		const char* name;
		float weight;
		std::vector<Consideration> considerations;
		EnterFn enter;     // un cop, quan es tria
		UpdateFn execute;  // cada frame, mentre es l'accio actual
		// Si no es nullptr, es l'accio d'emergencia: pot interrompre el temps minim d'una altra
		// quan aquesta dada passa de Brain::emergencyThreshold.
		InputFn emergency;
	};

	struct Brain
	{
		std::vector<Action> actions;
		UpdateFn perceive = nullptr;      // cada frame, abans de decidir
		float decideInterval = 0.2f;      // segons entre decisions
		bool  inertia = true;             // false = guanya sempre la puntuacio mes alta (per comparar)
		float inertiaBonus = 1.5f;
		float minActionTime = 2.0f;
		float emergencyThreshold = 0.7f;
	};

	float score(const Action& action, const Agent& a, const World& world);

	// Un frame de l'agent: percep, decideix si toca i executa l'accio. Requereix a.brain.
	void think(Agent& a, float dt, const World& world);

	// Per a les accions: "ja he acabat". Al frame seguent es torna a decidir, sense inercia.
	void release(Agent& a);
	// "No la puc fer": el mateix, i aquesta accio puntua 0 durant `seconds`.
	void discard(Agent& a, float seconds);
}
