#include "DemoCheck.h"
#include "engine/World.hpp"
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>

namespace {

bool igual(const Vector2& a, const Vector2& b) { return a.x == b.x && a.y == b.y; }

bool igual(const std::vector<Vector2>& a, const std::vector<Vector2>& b)
{
	if (a.size() != b.size()) return false;
	for (size_t i = 0; i < a.size(); ++i) if (!igual(a[i], b[i])) return false;
	return true;
}

bool igual(const std::vector<SeenEnemy>& a, const std::vector<SeenEnemy>& b)
{
	if (a.size() != b.size()) return false;
	for (size_t i = 0; i < a.size(); ++i)
		if (a[i].id != b[i].id || a[i].age != b[i].age || !igual(a[i].position, b[i].position)) return false;
	return true;
}

// Compara tots els camps publics (i la influencia) de dos agents.
bool igual(const Agent& a, const Agent& b, const World& w)
{
	bool ok = igual(a.path, b.path) && a.pathIndex == b.pathIndex && a.team == b.team && a.isLeader == b.isLeader &&
	          igual(a.destination, b.destination) && a.reachedDestination == b.reachedDestination && a.w == b.w &&
	          a.replanTimer == b.replanTimer && igual(a.patrolPoints, b.patrolPoints) && a.pointIndex == b.pointIndex &&
	          a.influenceRadius == b.influenceRadius && igual(a.position, b.position) && igual(a.velocity, b.velocity) &&
	          a.maxSpeed == b.maxSpeed && a.maxForce == b.maxForce && a.radius == b.radius && a.heading == b.heading &&
	          igual(a.target, b.target) && a.hasTarget == b.hasTarget && a.behavior == b.behavior &&
	          a.state == b.state && a.stateTime == b.stateTime && a.id == b.id && a.maxHealth == b.maxHealth &&
	          a.health == b.health && a.hitTargetId == b.hitTargetId && a.pendingHitId == b.pendingHitId &&
	          a.attackDamage == b.attackDamage && a.attackCooldown == b.attackCooldown && a.targetId == b.targetId &&
	          igual(a.lastKnownPos, b.lastKnownPos) && a.alerting == b.alerting && a.lostTimer == b.lostTimer &&
	          a.waitTimer == b.waitTimer && a.repathTimer == b.repathTimer && a.deafTimer == b.deafTimer &&
	          a.walkSpeed == b.walkSpeed && igual(a.basePosition, b.basePosition) &&
	          a.brain == b.brain && a.action == b.action && a.committed == b.committed && a.actionTime == b.actionTime &&
	          a.decideTimer == b.decideTimer && a.discardedAction == b.discardedAction && a.discardTimer == b.discardTimer &&
	          a.scores == b.scores && a.danger == b.danger && igual(a.seenEnemies, b.seenEnemies) && a.goalPoi == b.goalPoi &&
	          a.carriedPoi == b.carriedPoi && a.deliveredPois == b.deliveredPois && a.escaped == b.escaped;
	for (int y = 0; ok && y < w.heightTiles; ++y)
		for (int x = 0; ok && x < w.widthTiles; ++x)
			ok = (a.influenceAt(x, y) == b.influenceAt(x, y));
	return ok;
}

// Compara la part del mon que no son els agents.
bool igualTerreny(const World& a, const World& b)
{
	bool ok = a.agents.size() == b.agents.size() && a.objects.size() == b.objects.size() && a.pois.size() == b.pois.size();
	for (size_t i = 0; ok && i < a.pois.size(); ++i)
		ok = a.pois[i].type == b.pois[i].type && igual(a.pois[i].position, b.pois[i].position);
	for (int y = 0; ok && y < a.heightTiles; ++y)
		for (int x = 0; ok && x < a.widthTiles; ++x)
			ok = (a.isWalkable(x, y) == b.isWalkable(x, y));
	return ok;
}

} // namespace

int DemoCheck::updateVigilat(World& world, float dt)
{
	int violacions = 0;
	world.ensureAgentIds();
	for (size_t i = 0; i < world.agents.size(); ++i)
	{
		const World abans = world;
		world.agents[i].update(dt, world);
		bool net = igualTerreny(world, abans);
		for (size_t j = 0; net && j < world.agents.size(); ++j)
			if (j != i) net = igual(world.agents[j], abans.agents[j], world);
		if (!net) violacions++;
	}
	return violacions;
}

bool DemoCheck::escriu(const std::string& capcalera, const std::vector<Fila>& files, const std::string& extra,
                       const std::string& resultsMd, const std::string& resultsCsv)
{
	std::ofstream csv(resultsCsv);
	csv << "comprovacio;escenari;observat;segons;ok\n";
	std::ostringstream out;
	out << capcalera << "| Comprovacio | Escenari | Observat | Segons | OK |\n|---|---|---|---|---|\n";
	size_t be = 0;
	for (const Fila& f : files)
	{
		char t[32];
		std::snprintf(t, sizeof(t), "%.2f", f.t);
		if (f.t <= 0.0f) std::snprintf(t, sizeof(t), "-");
		out << "| " << f.que << " | " << f.escenari << " | " << f.observat << " | " << t << " | " << (f.ok ? "si" : "**NO**") << " |\n";
		csv << f.que << ';' << f.escenari << ';' << f.observat << ';' << t << ';' << (f.ok ? 1 : 0) << '\n';
		if (f.ok) be++;
	}
	out << "\n" << be << " de " << files.size() << " comprovacions correctes.\n" << extra;

	std::ofstream md(resultsMd);
	md << out.str();
	std::cout << out.str();
	return be == files.size();
}
