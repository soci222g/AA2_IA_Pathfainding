// FILE: Game implementation - main loop, rendering, input, animation wiring.
// FITS IN: see Game.hpp for the class contract; this file is the "how".
// EXTEND: see the EXTEND-tagged spots below - processInput's key chain,
// drawDecal's switch, weaponSuffix's switch, and drawObject's ObjectType
// switch are the most common places to hook in new behaviour.
#include "Game.hpp"
#include "DebugDraw.hpp"
#include "MapLoader.hpp"
#include "../core/renderer.hpp"
#include "../core/texture.hpp"
#include "../core/deltatimer.hpp"
#include "../core/logger.hpp"
#include "../BFS.h"
#include "../Dijkstra.h"
#include "../GreedyBest-FirstSearch.h"
#include "../AStar.h"
#include "../PathFollowingBehavior.h"
#include "../GuardFSM.h"
#include "../Perception.h"
#include "../ThiefAI.h"
#include <SDL2/SDL.h>
#include <string>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>
#include <algorithm>

namespace {

// Cheap integer hash (no state, no lookup table) used to derive per-tile
// ground variation deterministically from tile coordinates alone - the same
// tile always looks the same, with nothing stored per-tile.
uint32_t hashTile(int x, int y, uint32_t seed)
{
    uint32_t h = (uint32_t)(x * 374761393) ^ (uint32_t)(y * 668265263) ^ seed;
    h = (h ^ (h >> 13)) * 1274126177u;
    return h ^ (h >> 16);
}

// Ground is a single flat colour, code-drawn (no texture): a dark olive,
// with the grid dots a clearly lighter step of the same hue so they stay
// legible against the ground's own per-tile jitter.
const SDL_Color kGroundBase = { 0x48, 0x53, 0x3F, 255 };
const SDL_Color kGridColor  = { 0x6B, 0x7C, 0x5E, 255 };

Uint8 clampByte(int v) { return (Uint8)std::max(0, std::min(255, v)); }

// AA3 punto 2: numero entero dibujado con lineas (display de 7 segmentos), centrado
// en (cx, cy) y de altura h pixeles. DebugDraw no tiene texto; esto basta para
// numerar el orden de visita de las banderas.
void drawNumber(int cx, int cy, int value, int h, SDL_Color color)
{
    // Segmentos: a (arriba), b (arriba der.), c (abajo der.), d (abajo), e (abajo izq.), f (arriba izq.), g (medio)
    static const unsigned char kSegments[10] = { 0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F };
    const std::string digits = std::to_string(std::max(0, value));
    const int w = h / 2;
    const int gap = std::max(2, h / 4);
    int x = cx - ((int)digits.size() * (w + gap) - gap) / 2;
    const int top = cy - h / 2, mid = cy, bottom = cy + h / 2;
    for (char ch : digits) {
        unsigned char s = kSegments[ch - '0'];
        int l = x, r = x + w;
        if (s & 0x01) DebugDraw::line(l, top, r, top, color);
        if (s & 0x02) DebugDraw::line(r, top, r, mid, color);
        if (s & 0x04) DebugDraw::line(r, mid, r, bottom, color);
        if (s & 0x08) DebugDraw::line(l, bottom, r, bottom, color);
        if (s & 0x10) DebugDraw::line(l, mid, l, bottom, color);
        if (s & 0x20) DebugDraw::line(l, top, l, mid, color);
        if (s & 0x40) DebugDraw::line(l, mid, r, mid, color);
        x += w + gap;
    }
}

// One asset's worth of flatness fixed by maths: +/-3 luminance per tile so
// the ground isn't a single dead-flat colour, with zero extra art.
SDL_Color jitteredGroundColor(int tx, int ty)
{
    int jitter = (int)(hashTile(tx, ty, 0) % 7) - 3;   // -3..+3
    return SDL_Color{ clampByte(kGroundBase.r + jitter),
                       clampByte(kGroundBase.g + jitter),
                       clampByte(kGroundBase.b + jitter), 255 };
}

// A handful of decals (cracks / worn patches) scattered across the map by
// the same per-tile hash - variety without a second art asset.
// `decalModulus` is chosen so roughly 8 tiles map-wide get one, regardless
// of map size.
void drawDecal(int tx, int ty, int sx, int sy, float halfW, float halfH, int decalModulus)
{
    if (hashTile(tx, ty, 0xD3CA1u) % decalModulus != 0) {
        return;
    }
    SDL_Renderer *r = Renderer::Instance()->getRenderer();
    int kind = (int)(hashTile(tx, ty, 0xF00Du) % 2);
    // EXTEND: add a new decal kind here (bump the % 2 above to match the new
    // case count) - each case just needs to draw around (sx, sy) at a scale
    // relative to halfW/halfH so it stays proportional to the tile size.
    switch (kind) {
        case 0: {   // crack: a short dark zigzag
            SDL_SetRenderDrawColor(r, 0x2E, 0x36, 0x28, 255);
            int x0 = sx - (int)(halfW * 0.3f), y0 = sy;
            int x1 = sx,                       y1 = sy - (int)(halfH * 0.25f);
            int x2 = sx + (int)(halfW * 0.3f), y2 = sy + (int)(halfH * 0.15f);
            SDL_RenderDrawLine(r, x0, y0, x1, y1);
            SDL_RenderDrawLine(r, x1, y1, x2, y2);
            break;
        }
        default: {   // worn patch: a small pale diamond
            SDL_Color patch = { 0x5F, 0x6B, 0x50, 255 };
            DebugDraw::filledDiamond(sx, sy, (int)(halfW * 0.4f), (int)(halfH * 0.4f), patch);
            break;
        }
    }
}

// A single grid corner dot, faded out with distance from the cursor so the
// grid reads as a subtle cursor-local aid rather than a permanent overlay.
void drawGridDot(int sx, int sy, int mouseX, int mouseY)
{
    float dx = (float)(sx - mouseX);
    float dy = (float)(sy - mouseY);
    float dist = std::sqrt(dx * dx + dy * dy);
    const float fadeRadius = 700.0f;
    float t = 1.0f - std::min(dist / fadeRadius, 1.0f);   // 1 near cursor, 0 far away
    Uint8 alpha = (Uint8)(t * 255.0f);
    if (alpha == 0) {
        return;
    }
    SDL_Renderer *r = Renderer::Instance()->getRenderer();
    SDL_SetRenderDrawBlendMode(r, SDL_BLENDMODE_BLEND);
    SDL_SetRenderDrawColor(r, kGridColor.r, kGridColor.g, kGridColor.b, alpha);
    SDL_Rect dot = { sx - 2, sy - 2, 4, 4 };
    SDL_RenderFillRect(r, &dot);
    SDL_SetRenderDrawBlendMode(r, SDL_BLENDMODE_NONE);
}

// Character art: the "FREE Animated Isometric Hero" pack (data/x180p_Spritesheets).
// 16 facing directions at a 22.5-degree step, each direction its own pair of
// files - a Body sheet and a separate Shadow sheet sharing the same frame
// grid - per animation set. Frames are packed in a fixed-size grid (not a
// single row): 180x180 cells, row-major, however many rows/cols the sheet
// holds for that animation.
//
// Idle, WalkForward and Attack are loaded per weapon; Run/Death/Hit on demand
// (ensureExtraAnimation). Jump/Draw/Strafe/WalkBack are also in data/ if you
// want to add them. The facing index (0..15) doubles as the angle
// suffix via angleSuffix() below, and matches the pack's own convention:
// 0 = up/north, going clockwise.
const int   kNumDirections = 16;
const int   kSpriteFrameSize = 180;
const float kMovingSpeed = 5.0f;   // below this, the agent is "idle"

// Weapon variant -> the pack's filename suffix ("Idle_<suffix>", ...).
// There is no Attack_Unarmed sheet, so Unarmed has no attack animation.
// EXTEND: adding a Weapon (Game.hpp) means a case here (must match a real
// data/x180p_Spritesheets/<Set>_<Suffix> folder) and adding it to the
// preload loop in Game::init below.
const char *weaponSuffix(Weapon w)
{
    switch (w) {
        case Weapon::Sword: return "Sword";
        case Weapon::Bow:   return "Bow";
        default:            return "Unarmed";
    }
}
bool weaponHasAttack(Weapon w) { return w != Weapon::Unarmed; }

// Sprite anchor within a 180x180 frame: where the character's feet/shadow
// touch the ground. Measured from the Shadow layer's ground-contact point,
// which sits at a fixed pixel offset for every frame of a given animation
// (idle) and only wobbles a few px with the baked walk-cycle gait - stable
// enough for a single constant.
const float kSpriteAnchorX = 90.0f;   // horizontal centre of the 180px-wide cell
const float kSpriteAnchorY = 142.0f;  // ground line, ~38px up from the cell's bottom edge

// "000".."337": the pack's angle suffix for facing index 0..15.
std::string angleSuffix(int dir)
{
    char buf[4];
    std::snprintf(buf, sizeof(buf), "%03d", (int)(dir * (360.0f / kNumDirections)));
    return std::string(buf);
}

// Slice a sheet into its frame grid: fixed-size cells, row-major.
std::vector<SDL_Rect> gridFrames(const Texture *sheet, int frameSize)
{
    std::vector<SDL_Rect> frames;
    if (sheet == nullptr) {
        return frames;
    }
    int cols = sheet->width  / frameSize;
    int rows = sheet->height / frameSize;
    for (int row = 0; row < rows; ++row) {
        for (int col = 0; col < cols; ++col) {
            SDL_Rect r;
            setupRect(&r, col * frameSize, row * frameSize, frameSize, frameSize);
            frames.push_back(r);
        }
    }
    return frames;
}

// Map a screen-space direction vector to one of the kNumDirections facing
// codes (0 = up/north, clockwise), matching the sprite pack's own angles.
int dirFromScreenVec(float sx, float sy)
{
    // Screen space has +x right and +y down. Up is screen direction (0,-1).
    float deg = std::atan2(sy, sx) * 180.0f / 3.14159265f; // 0 = right
    float shifted = deg + 90.0f;                           // Up -> 0
    if (shifted < 0.0f) {
        shifted += 360.0f;
    }
    float step = 360.0f / kNumDirections;
    return (int)((shifted + step * 0.5f) / step) % kNumDirections;
}

// Facing d'una direccio del mon (projectada a la pantalla isometrica).
int dirFromWorldVec(const Vector2 &v)
{
    return dirFromScreenVec(v.x - v.y, (v.x + v.y) * 0.5f);
}

// AA4: abast i ritme del cop del jugador (ESPAI).
const float kPlayerHitTiles    = 1.5f;
const float kPlayerHitCooldown = 0.6f;   // el que dura l'animacio d'atac

// AA4: color del rombe de cada estat.
SDL_Color stateColor(StateFn state)
{
    if (state == GuardFSM::patrulla)     return SDL_Color{ 0x3c, 0xd0, 0x50, 0xff };   // verd
    if (state == GuardFSM::investiga)    return SDL_Color{ 0xff, 0xe0, 0x30, 0xff };   // groc
    if (state == GuardFSM::persegueix)   return SDL_Color{ 0xff, 0x90, 0x10, 0xff };   // taronja
    if (state == GuardFSM::ataca)        return SDL_Color{ 0xf0, 0x20, 0x20, 0xff };   // vermell
    if (state == GuardFSM::retirada)     return SDL_Color{ 0x40, 0x80, 0xff, 0xff };   // blau
    if (state == GuardFSM::tornaALaRuta) return SDL_Color{ 0xf0, 0xf0, 0xf0, 0xff };   // blanc
    return SDL_Color{ 0x50, 0x50, 0x50, 0xff };                                        // Abatut: gris
}

// AA4: color de cada accio del lladre (el rombe i la seva barra).
SDL_Color actionColor(int action)
{
    switch (action) {
        case ThiefAI::Roba:   return SDL_Color{ 0xff, 0xc8, 0x20, 0xff };   // or
        case ThiefAI::Escapa: return SDL_Color{ 0x3c, 0xd0, 0x50, 0xff };   // verd
        case ThiefAI::Fuig:   return SDL_Color{ 0xf0, 0x30, 0x30, 0xff };   // vermell
        case ThiefAI::Amagat: return SDL_Color{ 0xb0, 0x60, 0xff, 0xff };   // lila
        case ThiefAI::Curat:  return SDL_Color{ 0x30, 0xb0, 0xff, 0xff };   // blau
        default:              return SDL_Color{ 0x50, 0x50, 0x50, 0xff };
    }
}

const SDL_Color kBlack = { 0x00, 0x00, 0x00, 0xff };
const SDL_Color kGold  = { 0xff, 0xd0, 0x30, 0xff };

// AA4: a partir d'aquesta velocitat (unitats/s) el lladre corre en lloc de caminar.
const float kThiefRunSpeed = 250.0f;

} // namespace

Game::Game(int mapWidthTiles, int mapHeightTiles, int tileSize)
{
    init(mapWidthTiles, mapHeightTiles, tileSize);
}

Game::Game(const std::string &mapPath, int tileSize)
{
    MapData map;
    loadMapFile(mapPath, map);   // on failure: defaults (64x64, no objects)
    init(map.width, map.height, tileSize);
    for (const MapObjectSpec &spec : map.objects) {
        world_.addObject(spec.type, spec.tileX, spec.tileY, spec.tileIndex);
    }
    // AA3 punto 2: las banderas ("tile 0 x y") se pueden pisar; addObject las habia bloqueado.
    flags_ = FlagTour::collectFlags(world_);
}

void Game::init(int mapWidthTiles, int mapHeightTiles, int tileSize)
{
    // Isometric engine + tile-set-only isoMap (the actual tile grid is World's).
    iso_ = isoEngineNewIsoEngine();
    iso_->isoMap = isoMapCreateEmptyMap(tileSize);

    // Tiles. The tile set doubles as the sprite source for one-tile objects
    // (cube, fences, ...) placed via 'block'/'tile' map directives.
    texturePool_.AddTexture("data/isotiles.png");
    tilesetTex_ = texturePool_.GetTexture("isotiles.png");
    isoMapLoadTileSet(iso_->isoMap, tilesetTex_, 64, 80);

    // Character sprite sheets are not loaded here but in run(), once the
    // agents exist: their starting weapon depends on the map (AA4). See
    // ensureWeaponTextures, and the WATCH OUT on its declaration in Game.hpp
    // for why they aren't all loaded up front.

    // Tall billboard object sprite (trees).
    texturePool_.AddTexture("data/isotree.png");
    treeTex_ = texturePool_.GetTexture("isotree.png");

    isoEngineSetGameMode(iso_, GAME_MODE_OVERVIEW);

    // WATCH OUT: isoMapCreateEmptyMap halves tileSize internally, so
    // iso_->isoMap->tileSize is NOT the value passed into this function -
    // World must read the post-halving value back out, not the parameter.
    world_ = World(mapWidthTiles, mapHeightTiles, iso_->isoMap->tileSize);

    // Los 4 algoritmos de pathfinding comparten la interfaz Pathfinding (AA3, punto 1).
    algorithms_.clear();
    algorithmNames_.clear();
    algorithms_.push_back(std::make_unique<BFSPathfinding>());      algorithmNames_.push_back("BFS");
    algorithms_.push_back(std::make_unique<DijkstraPathfinding>()); algorithmNames_.push_back("Dijkstra");
    algorithms_.push_back(std::make_unique<GreedyPathfinding>());   algorithmNames_.push_back("Greedy Best-First");
    algorithms_.push_back(std::make_unique<AStarPathfinding>());    algorithmNames_.push_back("A*");
    algorithmIndex_ = 3;

    // Start with the mouse away from the screen edges, otherwise wherever the
    // OS cursor happened to be when the fullscreen window opened can trigger
    // edge-scroll immediately and the view drifts before you've touched anything.
    SDL_WarpMouseInWindow(Renderer::Instance()->getWindow(), WINDOW_WIDTH / 2, WINDOW_HEIGHT / 2);

    DeltaTimer::Instance()->deltaTimerInit();
}

Game::~Game()
{
    if (iso_ != nullptr) {
        isoEngineFreeIsoEngine(iso_);
    }
}

void Game::showLoadingScreen(const std::string &what, float progress)
{
    SDL_Renderer *r = Renderer::Instance()->getRenderer();

    // Pump the event queue. Without this, Windows sees a program that hasn't
    // touched its message queue in seconds, greys the window out and labels
    // it "Not responding" - which is exactly what a slow asset load used to
    // look like: a black window that ignored Esc and couldn't be closed.
    SDL_Event event;
    while (SDL_PollEvent(&event)) {
        if (event.type == SDL_QUIT) {
            running_ = false;   // run() then returns immediately
        }
        else if ((event.type == SDL_KEYDOWN || event.type == SDL_KEYUP) &&
                 event.key.keysym.scancode == SDL_SCANCODE_ESCAPE) {
            running_ = false;
        }
    }

    SDL_SetRenderDrawColor(r, 0x1e, 0x1e, 0x1e, 0xFF);
    SDL_RenderClear(r);

    // A bar across the middle of whatever size the window turned out to be.
    float clamped = std::max(0.0f, std::min(progress, 1.0f));
    int barW = (int)(WINDOW_WIDTH * 0.5f);
    int barH = 18;
    int barX = (WINDOW_WIDTH - barW) / 2;
    int barY = (WINDOW_HEIGHT - barH) / 2;

    SDL_Rect frame = { barX - 2, barY - 2, barW + 4, barH + 4 };
    SDL_SetRenderDrawColor(r, 0x6B, 0x7C, 0x5E, 0xFF);
    SDL_RenderDrawRect(r, &frame);

    SDL_Rect fill = { barX, barY, (int)(barW * clamped), barH };
    SDL_SetRenderDrawColor(r, 0x8F, 0xB3, 0x6E, 0xFF);
    SDL_RenderFillRect(r, &fill);

    SDL_RenderPresent(r);

    (void)what;   // label is for the log line in ensureWeaponTextures
}

void Game::ensureWeaponTextures(Weapon weapon)
{
    // Already loaded? Nothing to do - this is called on every animator
    // rebuild, not just the first one.
    for (Weapon loaded : loadedWeapons_) {
        if (loaded == weapon) {
            return;
        }
    }
    loadedWeapons_.push_back(weapon);

    // Idle + WalkForward (+ Attack where the weapon has one), Body + Shadow,
    // all 16 facing directions:
    // data/x180p_Spritesheets/<Set>_<Weapon>/<Set>_<Weapon>_<Layer>_<angle>.png
    std::vector<std::string> sets = { std::string("Idle_") + weaponSuffix(weapon),
                                      std::string("WalkForward_") + weaponSuffix(weapon) };
    if (weaponHasAttack(weapon)) {
        sets.push_back(std::string("Attack_") + weaponSuffix(weapon));
    }

    std::string label = std::string("Loading ") + weaponSuffix(weapon) + " sprites";
    Logger::Instance()->writeToLog(label + "...", "runlog.txt");

    int total = (int)sets.size() * kNumDirections * 2;
    int done  = 0;
    for (const std::string &set : sets) {
        std::string dir = "data/x180p_Spritesheets/" + set + "/";
        for (int d = 0; d < kNumDirections; ++d) {
            std::string angle = angleSuffix(d);
            texturePool_.AddTexture(dir + set + "_Body_"   + angle + ".png");
            texturePool_.AddTexture(dir + set + "_Shadow_" + angle + ".png");
            done += 2;
            // Every 8th sheet: redraw the bar and let the OS see us alive.
            // Not every sheet - with vsync on, each present costs a frame.
            if (done % 8 == 0) {
                showLoadingScreen(label, (float)done / (float)total);
            }
        }
    }
}

Animator Game::makeCharacterAnimator(Weapon weapon)
{
    // Build a walk + idle + (if the weapon has one) attack animation for each
    // of the 16 directions. Each animation's frame grid is read straight off
    // its sheet's pixel size (gridFrames), so per-animation frame counts (16
    // for idle, 24 for walk/attack) just work without hardcoding them here.
    // EXTEND: Death/Jump/Run/Draw/Hit/Strafe/WalkBack - add more sets here
    // once the engine has a reason to play them, then select them in
    // updateAnimations (below) the same way "walk"/"idle"/"attack" are.
    // The sheets this animator is about to look up may not be in the pool
    // yet (only the starting weapon's are preloaded) - pull them in first.
    ensureWeaponTextures(weapon);

    Animator anim;
    std::string idleSet   = std::string("Idle_")        + weaponSuffix(weapon);
    std::string walkSet   = std::string("WalkForward_") + weaponSuffix(weapon);
    std::string attackSet = std::string("Attack_")      + weaponSuffix(weapon);

    for (int d = 0; d < kNumDirections; ++d) {
        std::string angle = angleSuffix(d);

        Texture *walkBody   = texturePool_.GetTexture(walkSet + "_Body_"   + angle + ".png");
        Texture *walkShadow = texturePool_.GetTexture(walkSet + "_Shadow_" + angle + ".png");
        if (walkBody != nullptr) {
            Animation walk;
            walk.sheet       = walkBody;
            walk.shadowSheet = walkShadow;
            walk.frameSeconds = 0.03f;
            walk.loop = true;
            walk.frames = gridFrames(walkBody, kSpriteFrameSize);
            anim.add("walk" + std::to_string(d), walk);
        }

        Texture *idleBody   = texturePool_.GetTexture(idleSet + "_Body_"   + angle + ".png");
        Texture *idleShadow = texturePool_.GetTexture(idleSet + "_Shadow_" + angle + ".png");
        if (idleBody != nullptr) {
            Animation idle;
            idle.sheet       = idleBody;
            idle.shadowSheet = idleShadow;
            idle.frameSeconds = 0.08f;
            idle.loop = true;
            idle.frames = gridFrames(idleBody, kSpriteFrameSize);
            anim.add("idle" + std::to_string(d), idle);
        }

        if (weaponHasAttack(weapon)) {
            Texture *attackBody   = texturePool_.GetTexture(attackSet + "_Body_"   + angle + ".png");
            Texture *attackShadow = texturePool_.GetTexture(attackSet + "_Shadow_" + angle + ".png");
            if (attackBody != nullptr) {
                Animation attack;
                attack.sheet       = attackBody;
                attack.shadowSheet = attackShadow;
                attack.frameSeconds = 0.025f;
                attack.loop = false;   // one-shot: play() resets to frame 0, then holds the last frame
                attack.frames = gridFrames(attackBody, kSpriteFrameSize);
                anim.add("attack" + std::to_string(d), attack);
            }
        }
    }
    return anim;
}

void Game::ensureAgentVisuals()
{
    // Keep one animator + facing + weapon per agent, created lazily as agents appear.
    if (animators_.size() >= world_.agents.size()) {
        return;
    }
    // AA4: on hi ha guardies tothom porta espasa (sense arma no hi ha animacio d'atac).
    const Weapon startWeapon = hasGuards() ? Weapon::Sword : Weapon::Unarmed;
    while (animators_.size() < world_.agents.size()) {
        const Agent &a = world_.agents[animators_.size()];
        lastHealth_.push_back(a.health);
        lastState_.push_back(a.state);
        lastAction_.push_back(a.action);
        hurting_.push_back(false);
        animators_.push_back(makeCharacterAnimator(startWeapon));
        facing_.push_back(8);   // default facing = Down/south (180 degrees)
        weapons_.push_back(startWeapon);
        attacking_.push_back(false);
    }
}

bool Game::ensureExtraAnimation(size_t index, const std::string &set, const std::string &name,
                                int dir, float frameSeconds, bool loop)
{
    const std::string key = name + std::to_string(dir);
    if (animators_[index].has(key)) {
        return true;
    }
    const std::string folder = set + "_" + weaponSuffix(weapons_[index]);
    const std::string body   = folder + "_Body_"   + angleSuffix(dir) + ".png";
    const std::string shadow = folder + "_Shadow_" + angleSuffix(dir) + ".png";
    auto known = extraSheets_.find(body);
    if (known == extraSheets_.end()) {
        texturePool_.AddTexture("data/x180p_Spritesheets/" + folder + "/" + body);
        texturePool_.AddTexture("data/x180p_Spritesheets/" + folder + "/" + shadow);
        known = extraSheets_.insert({ body, texturePool_.GetTexture(body) != nullptr }).first;
    }
    if (!known->second) {
        return false;   // ja sabem que no hi es: no ho tornem a provar cada frame
    }
    Animation anim;
    anim.sheet        = texturePool_.GetTexture(body);
    anim.shadowSheet  = texturePool_.GetTexture(shadow);
    anim.frameSeconds = frameSeconds;
    anim.loop         = loop;
    anim.frames       = gridFrames(anim.sheet, kSpriteFrameSize);
    animators_[index].add(key, anim);
    return true;
}

void Game::updateAnimations(float dt)
{
    ensureAgentVisuals();
    for (size_t i = 0; i < world_.agents.size(); ++i) {
        // AA4: animacions que venen de la vida, dels cops i de l'estat. Els agents sense FSM
        // que no reben cops no entren en cap d'aquests casos.
        {
            const Agent &g = world_.agents[i];
            const bool wasHit = g.health < lastHealth_[i];
            lastHealth_[i] = g.health;
            if (!g.isAlive()) {
                attacking_[i] = hurting_[i] = false;
                // Un sol cop, i es queda a l'ultim frame. Sense el full, es queda en idle.
                const bool hasDeath = ensureExtraAnimation(i, "Death", "death", facing_[i], 0.04f, false);
                animators_[i].play((hasDeath ? "death" : "idle") + std::to_string(facing_[i]));
                animators_[i].update(dt);
                continue;
            }
            if (g.state == GuardFSM::ataca) {
                facing_[i] = dirFromWorldVec(Vector2(std::cos(g.heading), std::sin(g.heading)));
            }
            const std::string attackName = "attack" + std::to_string(facing_[i]);
            if (g.state != nullptr && g.hitTargetId >= 0 && animators_[i].has(attackName)) {
                animators_[i].play(attackName);
                attacking_[i] = true;
                hurting_[i] = false;
            }
            else if (wasHit && !attacking_[i] && weaponHasAttack(weapons_[i]) &&   // no hi ha Hit_Unarmed
                     ensureExtraAnimation(i, "Hit", "hit", facing_[i], 0.02f, false)) {
                animators_[i].play("hit" + std::to_string(facing_[i]));
                hurting_[i] = true;
            }
            if (hurting_[i]) {
                animators_[i].update(dt);
                if (!animators_[i].finished()) {
                    continue;
                }
                hurting_[i] = false;
            }
        }

        // A one-shot attack owns the animation until it plays out; don't let
        // the usual idle/walk motion logic below re-pick a state mid-swing.
        if (attacking_[i]) {
            animators_[i].update(dt);
            if (animators_[i].finished()) {
                attacking_[i] = false;
            } else {
                continue;
            }
        }

        const Agent &a = world_.agents[i];
        float speed = a.velocity.length();

        std::string motion;
        if (speed < kMovingSpeed) {
            motion = "idle";           // keep the last facing while stopped
        } else {
            motion = "walk";
            // Face the way we move, in screen space (project velocity to iso).
            if (a.state != GuardFSM::ataca) {   // AA4: atacant mira l'enemic encara que llisqui
                facing_[i] = dirFromWorldVec(a.velocity);
            }
            // AA4: els guardies corren quan persegueixen o fugen, i el lladre quan va rapid (si hi ha el full).
            if ((a.state == GuardFSM::persegueix || a.state == GuardFSM::retirada ||
                 (a.brain != nullptr && speed > kThiefRunSpeed)) &&
                ensureExtraAnimation(i, "Run", "run", facing_[i], 0.03f, true)) {
                motion = "run";
            }
        }
        animators_[i].play(motion + std::to_string(facing_[i]));
        animators_[i].update(dt);
    }
}

void Game::cycleWeapon()
{
    ensureAgentVisuals();
    if (world_.agents.empty() || selectedAgentIndex_ >= world_.agents.size()) {
        return;
    }
    size_t i = selectedAgentIndex_;

    // EXTEND: this switch is the cycle order (Unarmed -> Sword -> Bow -> ...);
    // add a case here for a new Weapon (see the enum in Game.hpp).
    Weapon next;
    switch (weapons_[i]) {
        case Weapon::Unarmed: next = Weapon::Sword;   break;
        case Weapon::Sword:   next = Weapon::Bow;     break;
        default:              next = Weapon::Unarmed; break;
    }
    weapons_[i] = next;
    animators_[i] = makeCharacterAnimator(next);   // rebuild against the new weapon's sheets
    attacking_[i] = false;
}

void Game::triggerAttack()
{
    ensureAgentVisuals();
    if (world_.agents.empty() || selectedAgentIndex_ >= world_.agents.size()) {
        return;
    }
    size_t i = selectedAgentIndex_;

    if (!world_.agents[i].isAlive() || world_.agents[i].brain != nullptr) {
        return;   // AA4: el lladre decideix ell
    }
    if (!weaponHasAttack(weapons_[i]) || attacking_[i]) {
        return;   // unarmed has no attack sheet; don't restart mid-swing
    }

    // AA4: en un mapa amb guardies, el blau seleccionat pega de veritat. Game nomes li DEMANA el
    // cop (pendingHitId): l'agent el publica en el seu update i la victima es resta la vida.
    if (hasGuards()) {
        Agent &attacker = world_.agents[i];
        if (attacker.state != nullptr || attacker.attackCooldown > 0.0f) {
            return;   // els guardies decideixen ells quan peguen
        }
        attacker.attackCooldown = kPlayerHitCooldown;
        const Agent *enemy = Perception::veuEnemic(attacker, world_, kPlayerHitTiles * world_.tileSize);
        if (enemy != nullptr) {
            attacker.pendingHitId = enemy->id;
            facing_[i] = dirFromWorldVec(enemy->position - attacker.position);
        }
        hurting_[i] = false;
    }

    std::string name = "attack" + std::to_string(facing_[i]);
    if (!animators_[i].has(name)) {
        return;
    }
    animators_[i].play(name);
    attacking_[i] = true;
}

void Game::cycleSelectedAgent(int direction)
{
    if (world_.agents.empty()) {
        return;
    }
    int n = (int)world_.agents.size();
    int idx = (int)selectedAgentIndex_;
    for (int tries = 0; tries < n; ++tries) {   // AA4: se salta els caiguts i els que han marxat (si tots ho son, no es mou)
        idx = (idx + direction + n) % n;
        if (world_.agents[idx].isPresent()) {
            selectedAgentIndex_ = (size_t)idx;
            return;
        }
    }
}

// WATCH OUT: worldToScreen and screenToWorld below must stay exact inverses
// of each other (every on-screen thing - ground, agents, mouse-picking - goes
// through one or the other). If you change the maths in one, mirror it in
// the other, or clicking a tile stops matching what's drawn there.
void Game::worldToScreen(const Vector2 &world, int &screenX, int &screenY) const
{
    point2DT p;
    p.x = world.x * iso_->zoomLevel + iso_->scrollX;
    p.y = world.y * iso_->zoomLevel + iso_->scrollY;
    isoEngineConvert2dToIso(&p);
    screenX = (int)p.x;
    screenY = (int)p.y;
}

Vector2 Game::screenToWorld(int screenX, int screenY) const
{
    // Inverse of worldToScreen: run the camera's scroll offset through the
    // iso->2D inverse to find which world point currently sits under the
    // given screen pixel.
    point2DT camOffset;
    camOffset.x = iso_->scrollX;
    camOffset.y = iso_->scrollY;
    isoEngineConvert2dToIso(&camOffset);

    point2DT centered;
    centered.x = (float)screenX - camOffset.x;
    centered.y = (float)screenY - camOffset.y;
    isoEngineConvertIsoTo2D(&centered);

    return Vector2(centered.x / iso_->zoomLevel, centered.y / iso_->zoomLevel);
}

Vector2 Game::screenCenterWorldPos() const
{
    return screenToWorld((int)(WINDOW_WIDTH * 0.5f), (int)(WINDOW_HEIGHT * 0.5f));
}

void Game::centerCameraOn(const Vector2 &worldPos)
{
    point2DT p;
    p.x = worldPos.x;
    p.y = worldPos.y;
    isoEngineCenterMap(iso_, &p, NULL);
}

point2DT Game::mapScrollForCenterOn(const Vector2 &worldPos) const
{
    // Same formula isoEngineCenterMap uses (iso/isoEngine.cpp), minus the
    // GAME_MODE_OBJECT_FOCUS branch we never use, and without touching iso_.
    point2DT p;
    p.x = worldPos.x;
    p.y = worldPos.y;
    isoEngineConvert2dToIso(&p);

    float zoom    = iso_->zoomLevel;
    float offsetX = WINDOW_WIDTH  / zoom * 0.5f;
    float offsetY = WINDOW_HEIGHT / zoom * 0.5f;

    point2DT scroll;
    scroll.x = std::floor(p.x * zoom) * 0.5f - offsetX * zoom * 0.5f;
    scroll.y = -std::floor(p.y * zoom) + offsetY * zoom;
    return scroll;
}

void Game::clampCameraToMap()
{
    // Bound mapScroll2Dpos itself (the same continuous accumulator WASD and
    // edge-scroll both add to) instead of snapping to a tile after the fact:
    // snapping post-hoc fought edge-scroll every single frame the mouse sat
    // on a screen edge - it kept re-pushing past the limit and getting
    // yanked back, which is what showed up as camera "flicker".
    //
    // mapScrollForCenterOn maps a world point through a 45-degree rotation,
    // so the allowed tile rectangle isn't an axis-aligned box in scroll
    // space - bound it using all 4 corners, not just 2 opposite ones.
    const int margin = 4;   // tiles of "overscroll" allowed past the edge
    int xs[2] = { -margin, world_.widthTiles  - 1 + margin };
    int ys[2] = { -margin, world_.heightTiles - 1 + margin };

    float loX = 0.0f, hiX = 0.0f, loY = 0.0f, hiY = 0.0f;
    bool first = true;
    for (int xi : xs) {
        for (int yi : ys) {
            point2DT s = mapScrollForCenterOn(world_.tileCenter(xi, yi));
            if (first) {
                loX = hiX = s.x;
                loY = hiY = s.y;
                first = false;
            } else {
                loX = std::min(loX, s.x); hiX = std::max(hiX, s.x);
                loY = std::min(loY, s.y); hiY = std::max(hiY, s.y);
            }
        }
    }

    float clampedX = std::max(loX, std::min(hiX, iso_->mapScroll2Dpos.x));
    float clampedY = std::max(loY, std::min(hiY, iso_->mapScroll2Dpos.y));

    if (clampedX != iso_->mapScroll2Dpos.x || clampedY != iso_->mapScroll2Dpos.y) {
        iso_->mapScroll2Dpos.x = clampedX;
        iso_->mapScroll2Dpos.y = clampedY;
        isoEngineConvertCartesianCameraToIsometric(iso_, &iso_->mapScroll2Dpos);
    }
}

void Game::updateMouseTarget()
{
    // Uses the same screenToWorld() transform the ground/grid/agents/objects
    // are drawn with, so the picked tile always matches what's on screen.
    // AA4: sense exercit blau (mapa del lladre) el clic no ha de tocar ningu.
    if (selectedAgentIndex_ >= world_.agents.size() || armyLeader() == nullptr) {
        return;
    }

    int mouseX, mouseY;
    SDL_GetMouseState(&mouseX, &mouseY);
    Vector2 worldPos = screenToWorld(mouseX, mouseY);

    int tileX, tileY;
    world_.worldToTile(worldPos, tileX, tileY);
    if (world_.inBounds(tileX, tileY)) {
        for (Agent &agent : world_.agents) {
            if (agent.team != Team::BLUE) {
                continue;   // punto 4: los rojos siguen su patrulla, el clic es para el ejercito azul
            }
            agent.target = world_.tileCenter(tileX, tileY);
            agent.hasTarget = true;
        }
        // AA3 punto 3: camino del ejercito (lider -> casilla clicada) para PathFollowing.
        computeArmyPath(world_.tileCenter(tileX, tileY));
        // Pathfinding del agente seleccionado: origen = su posicion, destino = la casilla clicada.
        lastStart_ = world_.agents[selectedAgentIndex_].position;
        lastGoal_  = world_.tileCenter(tileX, tileY);
        hasLastQuery_ = true;
        runPathfinding();
    }
}

void Game::selectAlgorithm(size_t index)
{
    if (index >= algorithms_.size()) {
        return;
    }
    algorithmIndex_ = index;
    if (hasLastQuery_) {
        runPathfinding();   // misma consulta con el nuevo algoritmo
    }
    else {
        std::string title = "IsoEngine - Pathfinding: " + algorithmNames_[algorithmIndex_] + " (haz clic para calcular)";
        SDL_SetWindowTitle(Renderer::Instance()->getWindow(), title.c_str());
    }
}

void Game::runPathfinding()
{
    if (!hasLastQuery_ || algorithms_.empty() || algorithmIndex_ >= algorithms_.size()) {
        return;
    }
    lastResult_ = algorithms_[algorithmIndex_]->findPath(lastStart_, lastGoal_, world_);

    // Pinta el orden de exploracion en el mapa de influencia del agente seleccionado
    // (F1): intensidad creciente con el orden en que se expandio cada casilla.
    // initInfluence reinicia el mapa a 0, asi que sustituye lo que hubiera pintado antes.
    if (selectedAgentIndex_ < world_.agents.size()) {
        Agent &agent = world_.agents[selectedAgentIndex_];
        agent.initInfluence(world_);
        const size_t n = lastResult_.exploredOrder.size();
        for (size_t i = 0; i < n; ++i) {
            int tx, ty;
            world_.worldToTile(lastResult_.exploredOrder[i], tx, ty);
            agent.setInfluence(tx, ty, 0.15f + 0.85f * (float)(i + 1) / (float)n);
        }
    }
    reportPathfinding();
}

void Game::reportPathfinding()
{
    char msg[256];
    if (lastResult_.found) {
        std::snprintf(msg, sizeof(msg),
                      "IsoEngine - %s | explorados: %d | coste: %.2f | tiempo: %.4f ms | camino: %d casillas",
                      algorithmNames_[algorithmIndex_].c_str(), lastResult_.exploredNodes, lastResult_.cost,
                      lastResult_.time, (int)lastResult_.path.size());
    }
    else {
        std::snprintf(msg, sizeof(msg), "IsoEngine - %s | sin camino (explorados: %d)",
                      algorithmNames_[algorithmIndex_].c_str(), lastResult_.exploredNodes);
    }
    SDL_SetWindowTitle(Renderer::Instance()->getWindow(), msg);
    Logger::Instance()->writeToLog(msg, "runlog.txt");
}

void Game::setArmyBehaviors(const ArmyBehaviors &army)
{
    army_ = army;
    armyPathFollowing_ = true;
    for (Agent &a : world_.agents) {
        if (a.team == Team::BLUE && army_.aa3 != nullptr) {
            a.behavior = army_.aa3;
        }
    }
}

Agent *Game::armyLeader()
{
    Agent *firstBlue = nullptr;
    for (Agent &a : world_.agents) {
        if (a.team != Team::BLUE || !a.isAlive()) {
            continue;   // AA4: si el lider cau, mana el primer blau viu (com ArmyController::leader)
        }
        if (a.isLeader) {
            return &a;
        }
        if (firstBlue == nullptr) {
            firstBlue = &a;
        }
    }
    return firstBlue;
}

void Game::computeArmyPath(const Vector2 &goal)
{
    if (!armyPathFollowing_ || armyLeader() == nullptr || algorithms_.empty()) {
        return;
    }
    // El plan lo hace ArmyController (punto 4): con w = 0 usa el algoritmo activo (teclas 1-4,
    // como en el punto 3); con w > 0, el A* tactico sobre el mapa de influencia del lider.
    armyCtl_.setBasePathfinding(algorithms_[algorithmIndex_].get());
    armyCtl_.setGoal(world_, goal);
    armyCtl_.takeReplanEvent();   // este plan ya se informa aqui

    char msg[256];
    const char *algo = (armyCtl_.params.w > 0.0f) ? "A* tactico" : algorithmNames_[algorithmIndex_].c_str();
    if (!armyCtl_.path().empty()) {
        std::snprintf(msg, sizeof(msg), "Ejercito (AA3 PathFollowing, %s, w=%.0f): camino del lider con %d waypoints, coste %.2f",
                      algo, armyCtl_.params.w, (int)armyCtl_.path().size(), armyCtl_.lastPlanCost());
    }
    else {
        std::snprintf(msg, sizeof(msg), "Ejercito (AA3 PathFollowing, %s): sin camino al objetivo, va en linea recta", algo);
    }
    Logger::Instance()->writeToLog(msg, "runlog.txt");
    if (armyCtl_.enemyCount() > 0) {
        reportTactical("objetivo nuevo");
    }
}

void Game::toggleArmyMode()
{
    if (army_.aa1 == nullptr || army_.aa3 == nullptr) {
        return;
    }
    armyPathFollowing_ = !armyPathFollowing_;
    armyCtl_.setEnabled(armyPathFollowing_);
    for (Agent &a : world_.agents) {
        if (a.team == Team::BLUE) {
            a.behavior = armyPathFollowing_ ? army_.aa3 : army_.aa1;
        }
    }
    if (armyPathFollowing_) {
        // Vuelve a calcular el camino hacia el objetivo actual del ejercito (si lo hay).
        Agent *leader = armyLeader();
        if (leader != nullptr && leader->hasTarget) {
            computeArmyPath(leader->target);
        }
    }
    else {
        armyCtl_.stop(world_);
    }
    const char *msg = armyPathFollowing_
        ? "IsoEngine - Ejercito: AA3 (flocking + PathFollowing). F para volver al AA1"
        : "IsoEngine - Ejercito: AA1 (flocking + Arrive, linea recta). F para PathFollowing";
    SDL_SetWindowTitle(Renderer::Instance()->getWindow(), msg);
    Logger::Instance()->writeToLog(msg, "runlog.txt");
}

void Game::followFlagTour()
{
    if (!hasTour_ || tourPath_.empty()) {
        const char *msg = "IsoEngine - R: primero calcula la ruta de banderas con T o Y (mapa aa3_flags)";
        SDL_SetWindowTitle(Renderer::Instance()->getWindow(), msg);
        return;
    }
    if (!armyPathFollowing_) {
        toggleArmyMode();   // recorrer la ruta necesita PathFollowing
    }
    for (Agent &a : world_.agents) {
        if (a.team == Team::BLUE) {
            a.target = tourPath_.back();
            a.hasTarget = true;
        }
    }
    armyCtl_.followFixedPath(world_, tourPath_);   // ruta fija: no se replanifica (se saltaria banderas)
    const char *msg = "IsoEngine - Ejercito recorriendo la ruta de banderas (PathFollowing)";
    SDL_SetWindowTitle(Renderer::Instance()->getWindow(), msg);
    Logger::Instance()->writeToLog(msg, "runlog.txt");
}

void Game::changeTacticalWeight(int direction)
{
    static const float kWeights[] = { 0.0f, 1.0f, 2.0f, 5.0f, 10.0f, 20.0f, 50.0f };
    const int n = (int)(sizeof(kWeights) / sizeof(kWeights[0]));
    int i = 0;
    while (i < n - 1 && kWeights[i] < armyCtl_.params.w - 1e-3f) {
        ++i;
    }
    i = std::max(0, std::min(n - 1, i + direction));
    armyCtl_.params.w = kWeights[i];
    // Replanifica ya con el nuevo w hacia el objetivo actual, para ver el cambio.
    if (armyPathFollowing_ && armyCtl_.hasGoal()) {
        computeArmyPath(armyCtl_.goal());
    }
    char msg[64];
    std::snprintf(msg, sizeof(msg), "w = %.0f", armyCtl_.params.w);
    reportTactical(msg);
}

void Game::toggleReplanning()
{
    armyCtl_.params.replanEnabled = !armyCtl_.params.replanEnabled;
    reportTactical(armyCtl_.params.replanEnabled ? "replanificacion activada" : "replanificacion desactivada");
}

void Game::reportTactical(const char *event)
{
    typedef ArmyController::Reason R;
    char msg[512];
    std::snprintf(msg, sizeof(msg),
                  "IsoEngine - Tactico | w=%.0f | replanificacion %s | enemigos %d | replans %d (O%d I%d E%d T%d) | %s | plan %.3f ms",
                  armyCtl_.params.w, armyCtl_.params.replanEnabled ? "ON" : "OFF", armyCtl_.enemyCount(),
                  armyCtl_.totalReplans(), armyCtl_.replans(R::Goal), armyCtl_.replans(R::Danger),
                  armyCtl_.replans(R::Blocked), armyCtl_.replans(R::Timer), event, armyCtl_.lastPlanMs());
    SDL_SetWindowTitle(Renderer::Instance()->getWindow(), msg);
    Logger::Instance()->writeToLog(msg, "runlog.txt");
}

void Game::computeFlagTour(bool bruteForce)
{
    if (flags_.empty()) {
        const char *msg = "IsoEngine - TSP: este mapa no tiene banderas (prueba con --map aa3_flags)";
        SDL_SetWindowTitle(Renderer::Instance()->getWindow(), msg);
        Logger::Instance()->writeToLog(msg, "runlog.txt");
        return;
    }
    if (world_.agents.empty() || selectedAgentIndex_ >= world_.agents.size() || algorithms_.size() < 4) {
        return;
    }

    // Origen: el agente seleccionado. Destino final: la ultima casilla clicada (o volver al origen).
    FlagTour::Tile start, goal;
    world_.worldToTile(world_.agents[selectedAgentIndex_].position, start.x, start.y);
    if (hasLastQuery_) {
        world_.worldToTile(lastGoal_, goal.x, goal.y);
    }
    else {
        goal = start;
    }

    // Matriz de distancias con A* (indice 3 de algorithms_), comun a los dos metodos.
    FlagTour::DistanceMatrix m = FlagTour::buildDistanceMatrix(start, flags_, goal, world_, *algorithms_[3]);
    if (!m.allReachable) {
        const char *msg = "IsoEngine - TSP: alguna bandera o el destino no son alcanzables desde el agente";
        SDL_SetWindowTitle(Renderer::Instance()->getWindow(), msg);
        Logger::Instance()->writeToLog(msg, "runlog.txt");
        hasTour_ = false;
        return;
    }

    // Fuerza bruta con limite de 2 s para no congelar el juego si un mapa tuviera muchas banderas.
    FlagTour::TourResult optimal   = FlagTour::solveBruteForce(m, 2000.0);
    FlagTour::TourResult heuristic = FlagTour::improveTwoOpt(m, FlagTour::solveNearestNeighbour(m));
    const FlagTour::TourResult &shown = bruteForce ? optimal : heuristic;

    tourPath_ = FlagTour::buildTourPath(m, shown.order);
    tourStops_.clear();
    std::string orderStr;
    for (size_t i = 1; i + 1 < shown.order.size(); ++i) {
        const FlagTour::Tile &f = m.points[shown.order[i]];
        tourStops_.push_back(world_.tileCenter(f.x, f.y));
        orderStr += (i > 1 ? " " : "") + std::string("(") + std::to_string(f.x) + "," + std::to_string(f.y) + ")";
    }
    hasTour_ = true;

    char msg[512];
    std::snprintf(msg, sizeof(msg),
                  "IsoEngine - TSP %s | K=%d | coste %.2f | fuerza bruta: %.2f en %.4f ms%s | vecino+2opt: %.2f en %.4f ms "
                  "(ratio %.3f) | matriz A*: %.3f ms | orden: %s",
                  bruteForce ? "[fuerza bruta]" : "[vecino+2opt]", (int)flags_.size(), shown.cost,
                  optimal.cost, optimal.timeMs, optimal.completed ? "" : " (cortada por tiempo)",
                  heuristic.cost, heuristic.timeMs, heuristic.cost / optimal.cost, m.timeMs, orderStr.c_str());
    SDL_SetWindowTitle(Renderer::Instance()->getWindow(), msg);
    Logger::Instance()->writeToLog(msg, "runlog.txt");
}

void Game::processInput()
{
    // EXTEND: new keybinding? Add an `else if` below matching the pattern
    // (SDL_KEYUP + scancode for a one-shot press; see update() for the
    // held-key/continuous style instead, e.g. WASD camera scroll).
    SDL_Event event;
    while (SDL_PollEvent(&event)) {
        if (event.type == SDL_QUIT) {
            running_ = false;
        }
        else if ((event.type == SDL_KEYDOWN || event.type == SDL_KEYUP) &&
                 event.key.keysym.scancode == SDL_SCANCODE_ESCAPE) {
            // Deliberately both halves of the keypress: quitting shouldn't
            // depend on the window happening to hold focus for the whole of
            // it. (Alt+F4 and the window's close box arrive as SDL_QUIT.)
            running_ = false;
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_F11) {
            // Escape hatch: if fullscreen looks wrong on this machine's
            // screen, drop to a window (and back) without rebuilding. Start
            // the program with --windowed to boot straight into windowed.
            Renderer::Instance()->toggleFullscreen();
        }
        else if (event.type == SDL_WINDOWEVENT &&
                 (event.window.event == SDL_WINDOWEVENT_SIZE_CHANGED ||
                  event.window.event == SDL_WINDOWEVENT_RESIZED)) {
            // WINDOW_WIDTH/HEIGHT are the screen size the camera maths uses,
            // so they have to follow the window - see renderer.hpp.
            Renderer::Instance()->refreshWindowSize();
        }
        else if (event.type == SDL_KEYUP &&
                 (event.key.keysym.scancode == SDL_SCANCODE_F1 || event.key.keysym.scancode == SDL_SCANCODE_I)) {
            // I is a second binding alongside F1 - on plenty of laptops F1 is
            // a media/brightness key by default (needs Fn+F1 for the actual
            // F1 keycode) and silently does nothing otherwise, so debug mode
            // shouldn't be reachable only through it.
            debugMode_ = !debugMode_;
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_G) {
            showGrid_ = !showGrid_;
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_TAB) {
            cycleWeapon();
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_SPACE) {
            triggerAttack();
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_LEFT) {
            // Selects which agent Click sets the target of, and (F1) whose
            // influence map is shown - works regardless of debug mode; only
            // the on-screen "which one is selected" marker needs F1.
            cycleSelectedAgent(-1);
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_RIGHT) {
            cycleSelectedAgent(1);
        }
        else if (event.type == SDL_KEYUP &&
                 event.key.keysym.scancode >= SDL_SCANCODE_1 && event.key.keysym.scancode <= SDL_SCANCODE_4) {
            // 1 = BFS, 2 = Dijkstra, 3 = Greedy Best-First, 4 = A*
            selectAlgorithm((size_t)(event.key.keysym.scancode - SDL_SCANCODE_1));
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_P) {
            // P: siguiente algoritmo
            if (!algorithms_.empty()) {
                selectAlgorithm((algorithmIndex_ + 1) % algorithms_.size());
            }
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_T) {
            computeFlagTour(true);    // T: orden optimo de banderas (fuerza bruta)
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_Y) {
            computeFlagTour(false);   // Y: orden aproximado (vecino mas cercano + 2-opt)
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_F) {
            toggleArmyMode();         // F: flocking del AA1 (Arrive) <-> AA3 (PathFollowing)
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_R) {
            followFlagTour();         // R: el ejercito recorre la ruta de banderas (T/Y)
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_N) {
            changeTacticalWeight(-1); // N: bajar w (0, 1, 2, 5, 10, 20, 50)
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_M) {
            changeTacticalWeight(+1); // M: subir w
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_E) {
            toggleReplanning();       // E: replanificacion dinamica ON/OFF
        }
        else if (event.type == SDL_KEYUP && event.key.keysym.scancode == SDL_SCANCODE_C) {
            followThief_ = true;      // C: la camera torna a seguir el lladre (AA4)
        }
        else if (event.type == SDL_MOUSEWHEEL) {
            // Zoom around the screen centre, not whatever tile the mouse
            // happens to be over (that could be anywhere, including past the
            // map edge right after edge-scrolling, landing you in empty space).
            Vector2 centerWorld = screenCenterWorldPos();
            point2DT center;
            center.x = centerWorld.x;
            center.y = centerWorld.y;
            iso_->tilePos = center;   // isoEngineZoomIn/Out re-centre on this
            if (event.wheel.y > 0) {
                isoEngineZoomIn(iso_);
            }
            else if (event.wheel.y < 0) {
                isoEngineZoomOut(iso_);
            }
        }
        else if (event.type == SDL_MOUSEBUTTONDOWN && event.button.button == SDL_BUTTON_LEFT) {
            // Set the steering target on click, not continuously on hover.
            // (updateMouseTarget reads the mouse position itself, fresh.)
            updateMouseTarget();
        }
    }
}

void Game::update(float dt)
{
    float step = iso_->mapScrollSpeed * dt;
    const point2DT scrollBefore = iso_->mapScroll2Dpos;

    // Camera scrolling: WASD. (Arrow keys are Left/Right = cycle selected
    // agent, see processInput - Up/Down are free but left unbound rather
    // than half-repurposing the arrow cluster.)
    const Uint8 *keys = SDL_GetKeyboardState(NULL);
    Vector2 scroll(0.0f, 0.0f);
    if (keys[SDL_SCANCODE_W]) scroll.y += step;
    if (keys[SDL_SCANCODE_S]) scroll.y -= step;
    if (keys[SDL_SCANCODE_A]) scroll.x -= step;
    if (keys[SDL_SCANCODE_D]) scroll.x += step;
    if (scroll.x != 0.0f || scroll.y != 0.0f) {
        iso_->mapScroll2Dpos.x += scroll.x;
        iso_->mapScroll2Dpos.y += scroll.y;
        isoEngineConvertCartesianCameraToIsometric(iso_, &iso_->mapScroll2Dpos);
    }

    // Mouse: resolve position and edge-scroll (the steering target itself is
    // only set on click; see processInput).
    isoEngineUpdateMousePos(iso_);
    if (iso_->gameMode == GAME_MODE_OVERVIEW) {
        isoEngineScrollMapWithMouse(iso_);
    }
    if (iso_->mapScroll2Dpos.x != scrollBefore.x || iso_->mapScroll2Dpos.y != scrollBefore.y) {
        followThief_ = false;   // AA4: la camera s'ha mogut a ma
    }

    // Keep the camera from panning far enough that the map scrolls off-screen.
    clampCameraToMap();

    // Advance the AI, then sync each agent's animation to its motion.
    world_.update(dt);
    // AA3 punto 4: influencia de los enemigos en el mapa del lider + disparadores de replanificacion.
    armyCtl_.update(world_, dt);
    if (armyCtl_.takeReplanEvent()) {
        reportTactical(ArmyController::reasonName(armyCtl_.lastReason()));
    }
    ensureAgentVisuals();
    reportStateChanges();
    reportActionChanges();
    updateAnimations(dt);

    for (const Agent &a : world_.agents) {
        if (followThief_ && a.brain != nullptr && a.isPresent()) {
            centerCameraOn(a.position);
            break;
        }
    }
}

void Game::render()
{
    SDL_Renderer *r = Renderer::Instance()->getRenderer();
    SDL_SetRenderDrawColor(r, 0x3b, 0x3b, 0x3b, 0x00);
    SDL_RenderClear(r);

    // Flat ground first: code-drawn (no texture), windowed to the visible
    // tiles, so it scales with World::tileSize automatically.
    drawGround();

    // Influence-map overlay (F1): tint each tile by the selected agent's own
    // influenceAt (Left/Right cycles which agent, when there's more than
    // one), right on top of the ground so objects/agents still draw
    // normally above it.
    if (debugMode_ && !world_.agents.empty()) {
        if (selectedAgentIndex_ >= world_.agents.size()) {
            selectedAgentIndex_ = 0;
        }
        const Agent &inspected = world_.agents[selectedAgentIndex_];
        float halfW = world_.tileSize * iso_->zoomLevel;
        float halfH = (world_.tileSize * 0.5f) * iso_->zoomLevel;
        for (int y = 0; y < world_.heightTiles; ++y) {
            for (int x = 0; x < world_.widthTiles; ++x) {
                float v = inspected.influenceAt(x, y);
                if (v == 0.0f) {
                    continue;
                }
                int sx, sy;
                worldToScreen(world_.tileCenter(x, y), sx, sy);
                float mag = std::min(std::fabs(v), 1.0f);
                SDL_Color c = (v > 0.0f)
                    ? SDL_Color{ 0xff, 0x60, 0x00, (Uint8)(mag * 160) }   // positive: warm
                    : SDL_Color{ 0x00, 0x90, 0xff, (Uint8)(mag * 160) };  // negative: cool
                DebugDraw::filledDiamond(sx, sy, (int)halfW, (int)halfH, c);
            }
        }
    }

    drawPointsOfInterest();   // AA4: a terra, sota els objectes i els agents

    ensureAgentVisuals();

    // Then objects + agents, back-to-front by isometric depth (world x + y).
    // The ground is flat, so this gives the same occlusion as full row
    // integration, but every sprite is always drawn (culled only by SDL against
    // the screen), so objects near the screen borders don't flicker.
    struct Drawable { float depth; int kind; size_t idx; };   // kind: 0 agent, 1 object
    std::vector<Drawable> drawList;
    drawList.reserve(world_.agents.size() + world_.objects.size());
    for (size_t i = 0; i < world_.agents.size(); ++i) {
        const Vector2 &p = world_.agents[i].position;
        drawList.push_back({ p.x + p.y, 0, i });
    }
    for (size_t j = 0; j < world_.objects.size(); ++j) {
        const Vector2 &p = world_.objects[j].position;
        drawList.push_back({ p.x + p.y, 1, j });
    }
    std::sort(drawList.begin(), drawList.end(),
              [](const Drawable &a, const Drawable &b) {
                  if (a.depth != b.depth) return a.depth < b.depth;
                  return a.kind > b.kind;   // at a tie, object first -> agent on top
              });
    for (const Drawable &d : drawList) {
        if (d.kind == 0) {
            drawAgent(d.idx);
        } else {
            drawObject(d.idx);
        }
    }
    drawGuardOverlay();   // AA4: estat i vida dels guardies i del lladre, sempre visible

    // Debug overlay (F1 to toggle): each agent's own steering target + a
    // line to it, and a marker on every object's logical (collision) tile
    // centre — useful for checking a sprite is actually drawn where its
    // blocked tile is.
    if (debugMode_) {
        const SDL_Color targetColor = { 0xff, 0xd2, 0x00, 0xff };
        const SDL_Color lineColor   = { 0x30, 0xd0, 0x30, 0xff };
        for (const Agent &agent : world_.agents) {
            if (!agent.hasTarget || !agent.isPresent()) {
                continue;
            }
            int sx, sy, tx, ty;
            worldToScreen(agent.position, sx, sy);
            worldToScreen(agent.target, tx, ty);
            DebugDraw::line(sx, sy, tx, ty, lineColor);
            DebugDraw::marker(tx, ty, (int)(6 * iso_->zoomLevel), targetColor);
        }

        // Camino calculado por el algoritmo activo (tecla 1-4 / P para cambiarlo).
        if (lastResult_.found) {
            const SDL_Color pathColor = { 0x00, 0xe5, 0xff, 0xff };
            for (size_t i = 1; i < lastResult_.path.size(); ++i) {
                int ax, ay, bx, by;
                worldToScreen(lastResult_.path[i - 1], ax, ay);
                worldToScreen(lastResult_.path[i], bx, by);
                DebugDraw::line(ax, ay, bx, by, pathColor);
            }
        }

        // Camino del ejercito (AA3 punto 3): linea verde lima, y en cada agente azul
        // una linea fina hasta el waypoint que esta siguiendo ahora.
        const std::vector<Vector2> &armyPath = armyCtl_.path();
        if (armyPathFollowing_ && armyPath.size() > 1) {
            const SDL_Color armyColor = { 0x7c, 0xff, 0x4f, 0xff };
            const SDL_Color waypointColor = { 0x7c, 0xff, 0x4f, 0x90 };
            for (size_t i = 1; i < armyPath.size(); ++i) {
                int ax, ay, bx, by;
                worldToScreen(armyPath[i - 1], ax, ay);
                worldToScreen(armyPath[i], bx, by);
                DebugDraw::line(ax, ay, bx, by, armyColor);
            }
            for (const Agent &a : world_.agents) {
                if (a.team != Team::BLUE || a.pathIndex < 0 || a.pathIndex >= (int)a.path.size()) {
                    continue;
                }
                int sx, sy, wx, wy;
                worldToScreen(a.position, sx, sy);
                worldToScreen(a.path[a.pathIndex], wx, wy);
                DebugDraw::line(sx, sy, wx, wy, waypointColor);
            }
        }

        // Equipo rojo (AA3 punto 4): su ruta de patrulla en rojo oscuro y un rombo rojo en cada
        // soldado. Su influencia se ve en el mapa del lider azul (seleccionado por defecto).
        {
            const SDL_Color routeColor = { 0xc0, 0x20, 0x20, 0xb0 };
            const SDL_Color redColor = { 0xff, 0x30, 0x30, 0xff };
            for (const Agent &a : world_.agents) {
                if (a.team != Team::RED) {
                    continue;
                }
                for (size_t i = 0; i < a.patrolPoints.size() && a.patrolPoints.size() > 1; ++i) {
                    int ax, ay, bx, by;
                    worldToScreen(a.patrolPoints[i], ax, ay);
                    worldToScreen(a.patrolPoints[(i + 1) % a.patrolPoints.size()], bx, by);
                    DebugDraw::line(ax, ay, bx, by, routeColor);
                }
                int sx, sy;
                worldToScreen(a.position, sx, sy);
                DebugDraw::marker(sx, sy, std::max(6, (int)(12 * iso_->zoomLevel)), redColor);
            }
        }

        // Recorrido por las banderas (tecla T/Y): linea magenta y numero de orden en cada bandera.
        if (hasTour_) {
            const SDL_Color tourColor = { 0xff, 0x40, 0xff, 0xff };
            const SDL_Color numberColor = { 0xff, 0xff, 0xff, 0xff };
            for (size_t i = 1; i < tourPath_.size(); ++i) {
                int ax, ay, bx, by;
                worldToScreen(tourPath_[i - 1], ax, ay);
                worldToScreen(tourPath_[i], bx, by);
                DebugDraw::line(ax, ay, bx, by, tourColor);
            }
            const SDL_Color shadowColor = { 0x00, 0x00, 0x00, 0xff };
            const int digitH = std::max(16, (int)(30 * iso_->zoomLevel));
            for (size_t i = 0; i < tourStops_.size(); ++i) {
                int sx, sy;
                worldToScreen(tourStops_[i], sx, sy);
                DebugDraw::marker(sx, sy, std::max(6, (int)(10 * iso_->zoomLevel)), tourColor);
                // Numero de orden de visita encima de la bandera (sombra negra para que se lea).
                const int ny = sy - digitH - 6;
                for (int o = 1; o <= 2; ++o) {
                    drawNumber(sx + o, ny + o, (int)i + 1, digitH, shadowColor);
                }
                drawNumber(sx, ny, (int)i + 1, digitH, numberColor);
                drawNumber(sx + 1, ny, (int)i + 1, digitH, numberColor);   // trazo de 2 px
            }
        }

        const SDL_Color blockColor = { 0xff, 0x20, 0x20, 0xff };
        for (const WorldObject &obj : world_.objects) {
            int sx, sy;
            worldToScreen(obj.position, sx, sy);
            DebugDraw::marker(sx, sy, (int)(5 * iso_->zoomLevel), blockColor);
        }

        // Which agent's influence map is currently shown above (only
        // meaningful, and only drawn, once there's more than one to
        // distinguish between). Left/Right arrows cycle it.
        if (world_.agents.size() > 1 && selectedAgentIndex_ < world_.agents.size()) {
            const SDL_Color selectColor = { 0x00, 0xff, 0xff, 0xff };
            int sx, sy;
            worldToScreen(world_.agents[selectedAgentIndex_].position, sx, sy);
            DebugDraw::marker(sx, sy, (int)(10 * iso_->zoomLevel), selectColor);
        }
    }

    SDL_RenderPresent(r);
}

bool Game::hasGuards() const
{
    return std::any_of(world_.agents.begin(), world_.agents.end(),
                       [](const Agent &a) { return a.state != nullptr; });
}

void Game::reportStateChanges()
{
    for (size_t i = 0; i < world_.agents.size(); ++i) {
        const Agent &a = world_.agents[i];
        if (a.state != lastState_[i]) {
            char msg[256];
            std::snprintf(msg, sizeof(msg), "IsoEngine - FSM | guardia %d | %s -> %s | vida %.0f",
                          a.id, GuardFSM::nomEstat(lastState_[i]), GuardFSM::nomEstat(a.state), a.health);
            SDL_SetWindowTitle(Renderer::Instance()->getWindow(), msg);
            Logger::Instance()->writeToLog(msg, "runlog.txt");
            lastState_[i] = a.state;
        }
    }
    // Si cau el blau seleccionat, es passa a un altre blau viu (per poder seguir pegant).
    if (selectedAgentIndex_ < world_.agents.size()) {
        const Agent &selected = world_.agents[selectedAgentIndex_];
        if (selected.team == Team::BLUE && !selected.isAlive()) {
            if (const Agent *leader = armyLeader()) {
                selectedAgentIndex_ = (size_t)(leader - world_.agents.data());
            }
        }
    }
}

void Game::reportActionChanges()
{
    const int kFallen = -2, kGone = -3;   // tambe s'avisa quan el lladre cau o marxa
    for (size_t i = 0; i < world_.agents.size(); ++i) {
        const Agent &a = world_.agents[i];
        const int now = !a.isAlive() ? kFallen : a.escaped ? kGone : a.action;
        if (a.brain == nullptr || now == lastAction_[i]) {
            continue;
        }
        const char *name = now == kFallen ? "Abatut" : now == kGone ? "Ha marxat" : ThiefAI::nomAccio(now);
        char msg[256];
        std::snprintf(msg, sizeof(msg), "IsoEngine - UTILITY | lladre | %s -> %s | vida %.0f | perill %.2f | tresors %d%s",
                      ThiefAI::nomAccio(lastAction_[i]), name, a.health, a.danger, (int)a.deliveredPois.size(),
                      a.isAlive() && a.carriedPoi >= 0 ? " | porta boti" : "");
        SDL_SetWindowTitle(Renderer::Instance()->getWindow(), msg);
        Logger::Instance()->writeToLog(msg, "runlog.txt");
        lastAction_[i] = now;
    }
}

void Game::drawPointsOfInterest()
{
    const float halfW = world_.tileSize * iso_->zoomLevel, halfH = halfW * 0.5f;
    for (size_t i = 0; i < world_.pois.size(); ++i) {
        const PointOfInterest &poi = world_.pois[i];
        int sx, sy;
        worldToScreen(poi.position, sx, sy);
        if (poi.type == PoiType::Treasure) {
            // El pedestal hi es sempre; el tresor, nomes si ningu se l'ha endut.
            DebugDraw::filledDiamond(sx, sy, (int)(halfW * 0.6f), (int)(halfH * 0.6f), SDL_Color{ 0x70, 0x58, 0x20, 0xff });
            if (ThiefAI::esAlSeuLloc(world_, (int)i)) {
                const int lift = (int)(halfH * 0.7f);
                DebugDraw::filledDiamond(sx, sy - lift, (int)(halfW * 0.3f) + 2, (int)(halfH * 0.9f) + 2, kBlack);
                DebugDraw::filledDiamond(sx, sy - lift, (int)(halfW * 0.3f), (int)(halfH * 0.9f), kGold);
            }
            continue;
        }
        // Sortida verda i font blava: la casella sencera, amb el centre mes clar.
        const bool exit = (poi.type == PoiType::Exit);
        DebugDraw::filledDiamond(sx, sy, (int)halfW, (int)halfH,
                                 exit ? SDL_Color{ 0x20, 0x90, 0x38, 0xff } : SDL_Color{ 0x20, 0x68, 0xb0, 0xff });
        DebugDraw::filledDiamond(sx, sy, (int)(halfW * 0.5f), (int)(halfH * 0.5f),
                                 exit ? SDL_Color{ 0x80, 0xf0, 0x90, 0xff } : SDL_Color{ 0x80, 0xd0, 0xff, 0xff });
    }
}

// Cinc barres verticals sobre un fons negre, en l'ordre de les accions (d'esquerra a dreta).
void Game::drawThiefScores(const Agent &thief, int sx, int bottomY)
{
    SDL_Renderer *r = Renderer::Instance()->getRenderer();
    const float zoom = iso_->zoomLevel;
    const int n = (int)thief.scores.size();
    const int barW = std::max(4, (int)(12 * zoom)), step = barW + 3, full = std::max(18, (int)(54 * zoom));
    const int left = sx - n * step / 2, top = bottomY - full;

    SDL_Rect back = { left - 3, top - 3, n * step + 3, full + 6 };
    SDL_SetRenderDrawColor(r, kBlack.r, kBlack.g, kBlack.b, 0xff);
    SDL_RenderFillRect(r, &back);
    for (int i = 0; i < n; ++i) {
        const int h = std::max(1, (int)(full * std::min(1.0f, thief.scores[i])));
        const SDL_Color c = actionColor(i);
        SDL_Rect bar = { left + i * step, bottomY - h, barW, h };
        SDL_SetRenderDrawColor(r, c.r, c.g, c.b, 0xff);
        SDL_RenderFillRect(r, &bar);
        if (i == thief.action) {   // l'accio actual, emmarcada en blanc
            SDL_Rect frame = { left + i * step - 2, top - 2, barW + 4, full + 4 };
            SDL_SetRenderDrawColor(r, 0xff, 0xff, 0xff, 0xff);
            SDL_RenderDrawRect(r, &frame);
        }
    }
}

void Game::drawGuardOverlay()
{
    const bool anyBrain = std::any_of(world_.agents.begin(), world_.agents.end(),
                                      [](const Agent &a) { return a.brain != nullptr; });
    if (!hasGuards() && !anyBrain) {
        return;
    }
    SDL_Renderer *r = Renderer::Instance()->getRenderer();
    const float zoom = iso_->zoomLevel;
    for (size_t i = 0; i < world_.agents.size(); ++i) {
        const Agent &a = world_.agents[i];
        if (a.escaped) {
            continue;
        }
        const bool guard = (a.state != nullptr);
        const bool thief = (a.brain != nullptr);
        int sx, sy;
        worldToScreen(a.position, sx, sy);

        // Blau seleccionat (el que pega amb ESPAI): rombe als peus.
        if (i == selectedAgentIndex_ && a.isAlive()) {
            DebugDraw::marker(sx, sy, std::max(6, (int)(14 * zoom)), SDL_Color{ 0x00, 0xff, 0xff, 0xff });
        }

        const int headY = sy - (int)(120 * zoom);
        if (guard || thief) {
            const int half = std::max(6, (int)(12 * zoom));
            DebugDraw::filledDiamond(sx, headY - half, half + 2, half + 2, kBlack);
            DebugDraw::filledDiamond(sx, headY - half, half, half,
                                     guard ? stateColor(a.state) : actionColor(a.isAlive() ? a.action : -1));
            if (thief && a.isAlive()) {
                drawThiefScores(a, sx, headY - 2 * half - 8);
                if (a.carriedPoi >= 0) {   // el boti, al costat del rombe
                    DebugDraw::filledDiamond(sx + 3 * half, headY - half, half + 1, half + 5, kBlack);
                    DebugDraw::filledDiamond(sx + 3 * half, headY - half, half - 1, half + 3, kGold);
                }
            }
        }
        // Barra de vida: els guardies i el lladre sempre, els blaus nomes si estan ferits.
        if (a.isAlive() && (guard || thief || a.health < a.maxHealth)) {
            const int w = std::max(20, (int)(44 * zoom)), h = std::max(3, (int)(5 * zoom));
            const float left = std::max(0.0f, std::min(1.0f, a.health / a.maxHealth));
            SDL_Rect back = { sx - w / 2 - 1, headY + 5, w + 2, h + 2 };
            SDL_Rect fill = { sx - w / 2, headY + 6, (int)(w * left), h };
            SDL_SetRenderDrawColor(r, 0x00, 0x00, 0x00, 0xff);
            SDL_RenderFillRect(r, &back);
            if (guard) SDL_SetRenderDrawColor(r, 0xe0, 0x40, 0x40, 0xff);
            else if (thief) SDL_SetRenderDrawColor(r, 0x50, 0xe0, 0x70, 0xff);
            else       SDL_SetRenderDrawColor(r, 0x50, 0xa0, 0xff, 0xff);
            SDL_RenderFillRect(r, &fill);
        }
    }
}

void Game::drawGround()
{
    // Which tiles are visible: inverse-project the four screen corners into
    // world space, then bound them in tile space. This over-shoots a little
    // (the axis-aligned box around a rotated diamond), which is fine - it's
    // still a small fraction of the full map, and never under-shoots.
    Vector2 corners[4] = {
        screenToWorld(0, 0),
        screenToWorld(WINDOW_WIDTH, 0),
        screenToWorld(0, WINDOW_HEIGHT),
        screenToWorld(WINDOW_WIDTH, WINDOW_HEIGHT),
    };
    int minX, minY, maxX, maxY;
    world_.worldToTile(corners[0], minX, minY);
    maxX = minX;
    maxY = minY;
    for (int i = 1; i < 4; ++i) {
        int tx, ty;
        world_.worldToTile(corners[i], tx, ty);
        minX = std::min(minX, tx); maxX = std::max(maxX, tx);
        minY = std::min(minY, ty); maxY = std::max(maxY, ty);
    }
    const int margin = 2;   // tiles of slack so edge diamonds aren't clipped
    minX = std::max(0, minX - margin);
    minY = std::max(0, minY - margin);
    maxX = std::min(world_.widthTiles  - 1, maxX + margin);
    maxY = std::min(world_.heightTiles - 1, maxY + margin);
    if (minX > maxX || minY > maxY) {
        return;
    }

    float halfW = world_.tileSize * iso_->zoomLevel;
    float halfH = world_.tileSize * 0.5f * iso_->zoomLevel;

    int totalTiles    = world_.widthTiles * world_.heightTiles;
    int decalModulus  = std::max(1, totalTiles / 8);   // ~8 decals, whole map

    for (int y = minY; y <= maxY; ++y) {
        for (int x = minX; x <= maxX; ++x) {
            int sx, sy;
            worldToScreen(world_.tileCenter(x, y), sx, sy);
            DebugDraw::filledDiamond(sx, sy, (int)halfW, (int)halfH, jitteredGroundColor(x, y));
            drawDecal(x, y, sx, sy, halfW, halfH, decalModulus);
        }
    }

    if (showGrid_) {
        // Dots at shared tile corners, not full grid lines - far less noise,
        // same readability - faded out with distance from the cursor.
        int mouseX, mouseY;
        SDL_GetMouseState(&mouseX, &mouseY);
        for (int y = minY; y <= maxY + 1; ++y) {
            for (int x = minX; x <= maxX + 1; ++x) {
                int sx, sy;
                worldToScreen(Vector2(x * (float)world_.tileSize, y * (float)world_.tileSize), sx, sy);
                drawGridDot(sx, sy, mouseX, mouseY);
            }
        }
    }
}

void Game::drawAgent(size_t index)
{
    if (world_.agents[index].escaped) {
        return;   // AA4: el lladre ja ha sortit del mapa
    }
    int sx, sy;
    worldToScreen(world_.agents[index].position, sx, sy);

    const SDL_Rect *clip  = animators_[index].clip();
    Texture        *sheet = animators_[index].sheet();
    if (clip == nullptr || sheet == nullptr) {
        return;
    }
    SDL_Rect c = *clip;
    // Anchor by the feet: kSpriteAnchorX/Y is the pack's ground-contact point
    // within its fixed 180x180 frame (see the constants' comment).
    int drawX = (int)(sx - kSpriteAnchorX * iso_->zoomLevel);
    int drawY = (int)(sy - kSpriteAnchorY * iso_->zoomLevel);

    // Shadow first, body on top - both share the same frame grid/clip rect.
    Texture *shadow = animators_[index].shadowSheet();
    if (shadow != nullptr) {
        shadow->textureRenderXYClipScale(drawX, drawY, &c, iso_->zoomLevel);
    }
    // AA4: el lladre, tenyit de lila per distingir-lo dels guardies. El full es compartit: es desfa.
    const bool tint = (world_.agents[index].brain != nullptr);
    if (tint) SDL_SetTextureColorMod(sheet->texture, 0xb0, 0x80, 0xff);
    sheet->textureRenderXYClipScale(drawX, drawY, &c, iso_->zoomLevel);
    if (tint) SDL_SetTextureColorMod(sheet->texture, 0xff, 0xff, 0xff);
}

// EXTEND: this if/else if chain is the ObjectType switch (see WorldObject.hpp)
// - add a branch here for a new ObjectType, with its own anchor/draw logic.
void Game::drawObject(size_t index)
{
    const WorldObject &obj = world_.objects[index];
    float zoom = iso_->zoomLevel;

    if (obj.type == ObjectType::TilesetTile || obj.type == ObjectType::Column) {
        // Draw tile-set tiles at the tile's isometric origin (exactly like a map
        // tile), but here in the depth-sorted pass so they interleave with agents.
        if (tilesetTex_ == nullptr) {
            return;
        }
        // Anchor at the same world-space point collision/agents/trees use (the
        // tile's centre), not the ground-layer's per-tile corner formula: the
        // tileset art's ground-contact diamond sits low in its 64x80 cell (the
        // same convention flat ground tiles use), so anchoring by the corner
        // instead of the footprint's own centre drew objects about a tile-row
        // away from the tile that's actually marked blocked.
        //
        // This offset is baked into the sprite's fixed 64x80 pixel art, not
        // World::tileSize - it must NOT scale with the tile grid's size, or
        // it drifts out of alignment the moment the two diverge (e.g. this
        // sprite sheet not yet being redrawn at the new tile resolution).
        const float kSpriteFootprintHalfHeightPx = 16.0f;
        int sx, sy;
        worldToScreen(obj.position, sx, sy);
        float anchorX = 32.0f;                                   // half of the 64px-wide clip
        float anchorY = 80.0f - kSpriteFootprintHalfHeightPx;     // vertical centre of the footprint diamond
        float drawX = sx - anchorX * zoom;
        float drawY = sy - anchorY * zoom;

        if (obj.type == ObjectType::Column) {
            // A tall wall = the cube tile (index 2) stacked upward. One tile wide
            // (no side overhang) but tall enough to hide an agent behind it.
            SDL_Rect cube;
            setupRect(&cube, 2 * 64, 0, 64, 80);
            const int   levels     = 2;      // wall height in cubes (tweak to taste)
            const float levelPixels = 34.0f;  // vertical spacing between stacked cubes
            for (int level = 0; level < levels; ++level) {
                tilesetTex_->textureRenderXYClipScale(
                    (int)drawX, (int)(drawY - level * levelPixels * zoom), &cube, zoom);
            }
        } else {
            SDL_Rect clip;
            setupRect(&clip, obj.tileIndex * 64, 0, 64, 80);
            tilesetTex_->textureRenderXYClipScale((int)drawX, (int)drawY, &clip, zoom);
        }
        return;
    }

    // Tall billboard (tree): anchor by its base.
    Texture *tex = treeTex_;
    if (tex == nullptr) {
        return;
    }
    int sx, sy;
    worldToScreen(obj.position, sx, sy);
    float anchorX = tex->width * 0.5f;
    float anchorY = tex->height - 10.0f;
    tex->textureRenderXYClipScale(
        (int)(sx - anchorX * zoom),
        (int)(sy - anchorY * zoom),
        NULL, zoom);
}

void Game::run()
{
    // Carrega els sprites abans de comencar i descarta el temps que ha trigat: si no, el
    // primer dt valdria uns quants segons i els agents farien un salt.
    ensureAgentVisuals();
    DeltaTimer::Instance()->deltaTimerUpdate();
    while (running_) {
        processInput();
        DeltaTimer::Instance()->deltaTimerUpdate();
        float dt = (float)DeltaTimer::Instance()->deltaTimerGetDeltatime();
        dt = std::min(dt, 0.1f);   // una carrega o una pausa llarga no ha de teletransportar ningu
        update(dt);
        render();
    }
}
