#include "TacticalDemo.h"
#include "ArmyBehaviors.h"
#include "ArmyController.h"
#include "RedTeam.h"
#include "AStar.h"
#include "engine/MapLoader.hpp"
#include "engine/World.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <vector>

namespace {

const int   kTileSize   = 64;
const float kDt         = 1.0f / 60.0f;
const float kSimSeconds = 60.0f;
const float kArrive     = 1.5f;  // casillas

std::string fmt(const char* f, double v)
{
	char buf[64];
	std::snprintf(buf, sizeof(buf), f, v);
	return buf;
}

struct Config { const char* name; float w; bool replan; };

struct Result
{
	double leaderArrival = -1.0;   // s
	int    arrived = 0;            // agentes que han llegado
	double lastArrival = -1.0;     // s
	double exposure = 0.0;         // suma de influencia * dt, media por agente (influencia·s)
	double timeInRange = 0.0;      // s al alcance de algun enemigo (influencia > 0), media por agente
	double minEnemyDist = std::numeric_limits<double>::infinity(); // casillas
	int    replans[(int)ArmyController::Reason::Count] = { 0 };
	float  firstPlanCost = 0.0f;
	size_t firstPlanLen = 0;
	double planMsMean = 0.0;
};

Result run(const MapData& map, const std::vector<RedTeam::Route>& routes, const ArmyBehaviors& army,
           CompositeBehavior* redBehavior, AStarPathfinding& base, const Config& cfg, int gx, int gy,
           const std::string& label, std::ostream& csv)
{
	World world(map.width, map.height, kTileSize);
	for (const MapObjectSpec& o : map.objects) world.addObject(o.type, o.tileX, o.tileY, o.tileIndex);
	spawnBlueArmy(world, army.aa3);
	RedTeam::spawn(world, routes, redBehavior);

	ArmyController ctl;
	ctl.setBasePathfinding(&base);
	ctl.params.w = cfg.w;
	ctl.params.replanEnabled = cfg.replan;

	const Vector2 goal = world.tileCenter(gx, gy);
	for (Agent& a : world.agents) if (a.team == Team::BLUE) { a.target = goal; a.hasTarget = true; }
	ctl.setGoal(world, goal);

	Result res;
	res.firstPlanCost = ctl.lastPlanCost();
	res.firstPlanLen = ctl.path().size();
	double planMsSum = ctl.lastPlanMs();
	int planN = 1;

	const float tile = (float)world.tileSize;
	std::vector<double> arrivedAt(world.agents.size(), -1.0);
	int blues = 0;
	for (const Agent& a : world.agents) if (a.team == Team::BLUE) blues++;
	double cumExposure = 0.0;
	const int frames = (int)std::lround(kSimSeconds / kDt);

	for (int f = 1; f <= frames; ++f)
	{
		world.update(kDt);
		ctl.update(world, kDt);
		if (ctl.takeReplanEvent()) { planMsSum += ctl.lastPlanMs(); planN++; }
		const double t = f * kDt;

		Agent* lead = ctl.leader(world);
		Vector2 c(0.0f, 0.0f);
		for (size_t i = 0; i < world.agents.size(); ++i)
		{
			const Agent& a = world.agents[i];
			if (a.team != Team::BLUE) continue;
			c += a.position;
			int tx, ty;
			world.worldToTile(a.position, tx, ty);
			float inf = lead->influenceAt(tx, ty); // mapa del equipo (pintado por el lider)
			if (inf > 0.0f) { cumExposure += inf * kDt; res.timeInRange += kDt; }
			for (const Agent& e : world.agents)
				if (e.team == Team::RED)
					res.minEnemyDist = std::min(res.minEnemyDist, (double)(distance(a.position, e.position) / tile));
			if (arrivedAt[i] < 0 && distance(a.position, goal) < kArrive * tile)
			{
				arrivedAt[i] = t;
				if (a.isLeader) res.leaderArrival = t;
			}
		}
		c = c * (1.0f / blues);
		if (f % 30 == 0)
			csv << label << ',' << cfg.name << ',' << fmt("%.1f", t) << ',' << fmt("%.2f", c.x / tile) << ','
			    << fmt("%.2f", c.y / tile) << ',' << fmt("%.3f", cumExposure / blues) << ',' << ctl.totalReplans() << '\n';
	}

	for (double t : arrivedAt)
	{
		if (t < 0) continue;
		res.arrived++;
		res.lastArrival = std::max(res.lastArrival, t);
	}
	res.exposure = cumExposure / blues;
	res.timeInRange /= blues;
	for (int r = 0; r < (int)ArmyController::Reason::Count; ++r) res.replans[r] = ctl.replans((ArmyController::Reason)r);
	res.planMsMean = planMsSum / planN;
	return res;
}

} // namespace

bool runTacticalDemo(const std::string& resultsMd, const std::string& resultsCsv)
{
	const std::string mapPath = "data/maps/aa3_tactic.map";
	MapData map;
	if (!loadMapFile(mapPath, map))
	{
		std::cerr << "No se pudo cargar " << mapPath << "\n";
		return false;
	}
	std::vector<RedTeam::Route> routes;
	if (!RedTeam::loadPatrols(RedTeam::patrolsPathFor(mapPath), routes) || routes.empty())
	{
		std::cerr << "No se pudo cargar " << RedTeam::patrolsPathFor(mapPath) << "\n";
		return false;
	}

	AStarPathfinding base, fallback;
	ArmyBehaviors army = createArmyBehaviors(&fallback);
	CompositeBehavior* redBehavior = RedTeam::createRedBehavior();

	const Config configs[] = {
		{ "w=0 (A* punto 3)",      0.0f,  true },
		{ "w=2",                   2.0f,  true },
		{ "w=5",                   5.0f,  true },
		{ "w=10",                 10.0f,  true },
		{ "w=20",                 20.0f,  true },
		{ "w=10 sin replanificar", 10.0f, false },
	};
	struct Goal { const char* label; const char* desc; int x, y; };
	const Goal goals[] = {
		{ "este",    "objetivo (58,32), detras de las dos centinelas", 58, 32 },
		{ "noreste", "objetivo (60,6), detras de la patrulla norte",   60, 6 },
	};

	std::ofstream csv(resultsCsv);
	csv << "objetivo,config,t_s,centro_x,centro_y,exposicion_acumulada,replanificaciones\n";

	std::ostringstream out;
	out << "## Pathfinding tactico y dinamico (aa3_tactic.map, " << routes.size() << " soldados rojos)\n\n"
	    << "Ejercito azul de 20 agentes (flocking + PathFollowing), " << kSimSeconds << " s simulados a 60 FPS. "
	    << "Exposicion = suma de la influencia enemiga bajo cada agente por segundo (media por agente). "
	    << "Al alcance = segundos con influencia > 0 (media por agente). "
	    << "Replanificaciones: O = objetivo, I = influencia en el tramo, E = enemigo en el camino, T = temporizador.\n\n";

	for (const Goal& g : goals)
	{
		out << "### " << g.desc << "\n\n"
		    << "| Configuracion | Coste plan inicial | Waypoints | Lider llega (s) | Llegan | Ultimo (s) "
		    << "| Exposicion (influencia·s) | Al alcance (s) | Dist. min. a un enemigo (casillas) "
		    << "| Replanificaciones (O/I/E/T) | Tiempo medio de plan (ms) |\n"
		    << "|---|---|---|---|---|---|---|---|---|---|---|\n";
		for (const Config& cfg : configs)
		{
			Result r = run(map, routes, army, redBehavior, base, cfg, g.x, g.y, g.label, csv);
			typedef ArmyController::Reason R;
			out << "| " << cfg.name << " | " << fmt("%.1f", r.firstPlanCost) << " | " << r.firstPlanLen
			    << " | " << (r.leaderArrival >= 0 ? fmt("%.1f", r.leaderArrival) : "-")
			    << " | " << r.arrived << "/20"
			    << " | " << (r.lastArrival >= 0 ? fmt("%.1f", r.lastArrival) : "-")
			    << " | " << fmt("%.2f", r.exposure) << " | " << fmt("%.1f", r.timeInRange)
			    << " | " << fmt("%.1f", r.minEnemyDist)
			    << " | " << r.replans[(int)R::Goal] << "/" << r.replans[(int)R::Danger] << "/"
			    << r.replans[(int)R::Blocked] << "/" << r.replans[(int)R::Timer]
			    << " | " << fmt("%.3f", r.planMsMean) << " |\n";
			std::cout << g.label << " " << cfg.name << " hecho\n";
		}
		out << "\n";
	}

	std::ofstream md(resultsMd);
	md << out.str();
	std::cout << "\n" << out.str();
	return true;
}
