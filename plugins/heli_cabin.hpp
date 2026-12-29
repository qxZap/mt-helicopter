// heli_cabin.hpp -- leaving a seat, a flight without a pilot, the fitted engine, spray over water (27 Dec 2026, air15); included by heli.hpp, namespace heli.
// aircraft.ini, the aircraft's own section: Aisle=x0,x1,y,z (cm, vehicle frame: the walkway on the cabin's floor), FactoryHp=, LegacyEngine=<engine asset>.
struct Cabin { bool on = false; double x0 = 0, x1 = 0, y = 0, z = 0; double hp = 0, burn = 0 /* l a minute at full power */; std::string legacy; };
static Cabin readCabin(const wchar_t* sec) {
    Cabin c; c.on = swscanf(srcGet(sec, L"Aisle").c_str(), L"%lf,%lf,%lf,%lf", &c.x0, &c.x1, &c.y, &c.z) == 4;
    c.burn = srcNum(sec, L"FuelPerMinute", !wcscmp(sec, L"Helicopter") ? 40 : !wcscmp(sec, L"Airliner") ? 320 : !wcscmp(sec, L"Cessna") ? 6 : 0);
    c.hp = srcNum(sec, L"FactoryHp", 0); const std::wstring l = srcGet(sec, L"LegacyEngine"); for (wchar_t w : l) c.legacy += (char)w;
    return c;
}
static Cabin heliCabin; static std::unordered_map<std::string, Cabin> planeCabin;
static const Cabin& cabinOf(const Craft& h) { static const Cabin none; if (h.kind == HELI && !h.hp->data) return heliCabin; const Profile* p = h.pf ? h.pf : h.hp; auto i = planeCabin.find(p->sec); return i == planeCabin.end() ? none : i->second; }

// ---- out of a seat: onto the cabin's floor beside it, in flight too ----
static V aisleSpot(const Cabin& c, double seatX) { return {clampd(seatX, c.x0, c.x1), c.y, c.z}; }
static bool inCabin(const Cabin& c, V p) { return p.x > c.x0 - 200 && p.x < c.x1 + 200 && fabs(p.y - c.y) < 200 && p.z > c.z && p.z < c.z + 220; }   // p = a standing person's middle
static V bodyOf(uintptr_t v, V w) { const V d = w - vec(v, fLoc); return {dot(d, vec(v, fFwd)), dot(d, vec(v, fRight)), dot(d, vec(v, fUp))}; }
static void standIn(uintptr_t me, uintptr_t v, V spot) {
    static uintptr_t cCh = api->find_object("Class", "Character", "/Script/Engine"), fMode = api->find_object("Function", "SetMovementMode", "CharacterMovementComponent"), cMv = api->find_object("Class", "MovementComponent", "/Script/Engine");
    static const int oMv = cCh ? off(cCh, "CharacterMovement") : -1, oV = cMv ? off(cMv, "Velocity") : -1;
    if (!fSetLocRot) return;
    const V at = vec(v, fLoc) + vec(v, fFwd) * spot.x + vec(v, fRight) * spot.y + vec(v, fUp) * (spot.z + 90), f = vec(v, fFwd); const double rot[3] = {0, atan2(f.y, f.x) / D2R, 0};
    alignas(16) unsigned char q[0x200] = {0}; memcpy(q + off(fSetLocRot, "NewLocation"), &at, 24); memcpy(q + off(fSetLocRot, "NewRotation"), rot, 24); q[off(fSetLocRot, "bTeleport")] = 1;
    api->process_event(me, fSetLocRot, q);
    const uintptr_t mv = oMv >= 0 ? get<uintptr_t>(me + oMv) : 0; if (!mv || !fMode || oV < 0) return;
    const V zero{}; wr(mv + oV, &zero, 24);          // still, relative to the floor: the floor carries the walker
    for (int m : {3, 1}) { unsigned char k[8] = {0}; k[0] = (unsigned char)m; api->process_event(mv, fMode, k); }   // falling, then walking: entering Walking looks for the floor and stands on it at once
}
struct Leaver { Ref craft; double seatX = 0, until = 0; V spot; };
static void leaveSeat(uintptr_t pc, Leaver& w);
// air20: the machine that owns the world stands every player, a guest's machine only its own (it is the one that decides where its player walks)
static void cabinTick() {
    static std::unordered_map<uintptr_t, Leaver> who;
    for (auto i = who.begin(); i != who.end();) i = std::any_of(players.begin(), players.end(), [&](const Ref& p) { return p.o == i->first && alive(p); }) ? std::next(i) : who.erase(i);
    for (auto& p : players) if (alive(p)) leaveSeat(p.o, who[p.o]);
}
static void leaveSeat(uintptr_t pc, Leaver& w) {
    static uintptr_t fPar = api->find_object("Function", "GetAttachParent", "SceneComponent"), fCL = api->find_object("Function", "K2_GetComponentLocation", "SceneComponent"); Ref& craft = w.craft; double &seatX = w.seatX, &until = w.until; V& spot = w.spot;
    static uintptr_t cChar = api->find_object("Class", "Character", "/Script/Engine");
    const uintptr_t me = oCtlPawn >= 0 ? get<uintptr_t>(pc + oCtlPawn) : 0; if (!me || !aliveObj(me)) { craft = Ref{}; return; }
    uintptr_t v = 0; double x = 1e6;                 // the pilot sits ahead of the aisle
    if (crafts.count(me)) v = me;
    else if (fPar) { uintptr_t root = 0, par = 0; api->process_event(me, fRoot, &root); if (aliveObj(root)) api->process_event(root, fPar, &par); if (par && crafts.count(outerOf(par))) { v = outerOf(par); x = bodyOf(v, vec(par, fCL)).x; } }
    if (v) { craft = refOf(v); seatX = x; until = 0; return; }
    if (!alive(craft) || !crafts.count(craft.o) || !cChar || !api->is_a(classOf(me), cChar)) { craft = Ref{}; return; }
    const Cabin& c = cabinOf(crafts[craft.o]);
    if (!c.on) { craft = Ref{}; return; }
    if (until == 0) { until = now_s + 1.5; spot = aisleSpot(c, seatX); const V b = bodyOf(craft.o, vec(me, fLoc)); standIn(me, craft.o, spot); MT_LOG("aircraft: out of a seat of %s: the game stood %s at %.0f %.0f %.0f, now in the cabin at %.0f %.0f %.0f", objName(classOf(craft.o)).c_str(), pc == localPC.o ? "the player" : "another player", b.x, b.y, b.z, spot.x, spot.y, spot.z); return; }
    if (!inCabin(c, bodyOf(craft.o, vec(me, fLoc)))) { standIn(me, craft.o, spot); MT_LOG("aircraft: %s put back into the cabin", pc == localPC.o ? "the player" : "another player"); }   // the game's own seat exit moved them after us, or the aircraft flew on without them
    if (now_s > until) craft = Ref{};
}

// ---- nobody at the controls in the air: it holds itself up until someone is ----
static bool engineOn(const Craft& h) { return (running(h.v.o) || h.left) && !h.flooded; }
static void unmanned(Craft& h, bool anyDriver, bool ground) {
    if (anyDriver || ground || h.flooded) { if (h.left) MT_LOG("aircraft %s: %s", objName(classOf(h.v.o)).c_str(), anyDriver ? "a pilot again" : "down without a pilot"); h.left = false; }
    else if (h.manned && running(h.v.o)) { h.left = true; MT_LOG("aircraft %s: the pilot left the seat in the air: it holds %s", objName(classOf(h.v.o)).c_str(), h.kind == HELI ? "its hover" : "its wings level"); }
    h.manned = anyDriver;
}

// ---- the fitted engine: its power over the factory engine's (boats.cpp's enginePowerHp, the same scale) ----
static double shareOf(double hp, double factory) { return hp > 0 && factory > 0 ? clampd(hp / factory, 0, 3) : 1; }
static double liftShare(double s) { return pow(s, 2.0 / 3.0); }   // a rotor's thrust goes with its power to the 2/3
// air27 (the user: "it barely eats fuel"): what an aircraft burns is ours, not the fitted engine asset's (an older helicopter carries its base truck's 350 hp diesel: 0.9 l a minute).
// Litres a minute at full power, a fifth of it at idle, more with an uprated engine. The machine that flies it takes it out of the tank the game counts; the game's own burn is part of it, not on top.
static double burnRate(double full, double share, double lever) { return full * (std::max)(share, 0.3) * (0.2 + 0.8 * clampd(lever, 0, 1)); }
static double fuelAfter(double was, double now, double burnt) { return now > was ? now : (std::max)(0.0, (std::min)(now, was - burnt)); }   // more than before: it was refuelled
static void burnFuel(Craft& h, double dt, bool engOn, double lever) {
    static const int oF = [] { uintptr_t s = api->find_object("ScriptStruct", "MTVehicleState", "/Script/MotorTown"); const int a = cVeh ? off(cVeh, "NetLC_VehicleState") : -1, b = s ? off(s, "Fuel") : -1; if (a < 0 || b < 0) MT_LOG("aircraft: the tank was NOT found, the game's own burn stays"); return a >= 0 && b >= 0 ? a + b : -1; }();
    const double full = cabinOf(h).burn; if (oF < 0 || full <= 0) return;
    if (!engOn) { h.tank = -1; h.burnt = 0; return; }
    h.burnt += burnRate(full, h.share, lever) * dt / 60;
    if (h.tank >= 0 && now_s < h.nextBurn) return;
    h.nextBurn = now_s + 0.5; const float now = get<float>(h.v.o + oF); if (!std::isfinite(now) || now <= 0) { h.tank = -1; h.burnt = 0; return; }
    const float to = h.tank < 0 ? now : (float)fuelAfter(h.tank, now, h.burnt); if (to != now) wr(h.v.o + oF, &to, 4);
    if (h.tank < 0) MT_LOG("aircraft %s: %.0f l in the tank, burns %.0f l a minute at full power", objName(classOf(h.v.o)).c_str(), now, burnRate(full, h.share, 1));
    h.tank = to; h.burnt = 0;
}
static void readEngine(Craft& h) {
    if (now_s < h.nextEng) return;
    h.nextEng = now_s + 1;
    static uintptr_t cE = api->find_object("Class", "MTEngineComponent", "/Script/MotorTown"), cD = api->find_object("Class", "MHEngineDataAsset", "/Script/MotorTown"), sP = api->find_object("ScriptStruct", "MTEngineProperty", "/Script/MotorTown"),
                     sT = api->find_object("ScriptStruct", "MTVehiclePartTurbocharger", "/Script/MotorTown"), sM = api->find_object("ScriptStruct", "MTTurbochargerFuelSettings", "/Script/MotorTown");
    static const int oD = cE ? off(cE, "EngineData") : -1, oP = cD ? off(cD, "EngineProperty") : -1, oT = sP ? off(sP, "MaxTorque") : -1, oR = sP ? off(sP, "MaxRPM") : -1, oF = sP ? off(sP, "FuelType") : -1, oW = sP ? off(sP, "MotorMaxPower") : -1,
                     oTb = cE ? off(cE, "Turbocharger") : -1, oOk = sT ? off(sT, "bIsValid") : -1, oGas = sT ? off(sT, "Gasoline") : -1, oDi = sT ? off(sT, "Diesel") : -1, oB = sM ? off(sM, "BaseTorqueMultiplier") : -1, oMu = sM ? off(sM, "TorqueMultiplier") : -1;
    const Cabin& c = cabinOf(h); const uintptr_t e = oEngComp >= 0 ? get<uintptr_t>(h.v.o + oEngComp) : 0, d = e && oD >= 0 ? get<uintptr_t>(e + oD) : 0;
    double s = 1, hp = 0; std::string n;
    if (d && oP >= 0 && oT >= 0 && oR >= 0) {
        n = objName(d); const uintptr_t p = d + oP; hp = get<float>(p + oT) / 1e4 * get<float>(p + oR) * 0.8 / 7121; if (oW >= 0 && get<float>(p + oW) > 0) hp = get<float>(p + oW) * 1.341;
        const int m = oF >= 0 && get<uint8_t>(p + oF) == 2 ? oDi : oGas;
        if (oTb >= 0 && oOk >= 0 && m >= 0 && oB >= 0 && oMu >= 0 && get<uint8_t>(e + oTb + oOk)) { const double k = get<float>(e + oTb + m + oB) * get<float>(e + oTb + m + oMu); if (k > 0 && k < 10) hp *= k; }
        // shortcut: an aircraft bought before it had an engine of its own carries its base truck's: that one counts as the factory engine, whoever fits it
        if (n != c.legacy) s = shareOf(hp, c.hp);
    }
    if (fabs(s - h.share) > 0.005 || n != h.engName) MT_LOG("aircraft %s: engine %s, %.0f hp of the factory's %.0f: %.0f%% of its thrust", objName(classOf(h.v.o)).c_str(), n.c_str(), hp, c.hp, 100 * (h.kind == HELI ? liftShare(s) : s));
    h.share = s; h.engName = n;
}

// ---- spray and wakes: rotor and propeller wash on the water, the hull through it ----
// The game's own water spray; the foam and the waves are the island plugin's, asked for through its exports when it is there.
static double washK(double height, double reach, double spin) { return clampd(1 - height / reach, 0, 1) * spin * spin; }
struct Spray { Ref c; double stop; };
static std::vector<Spray> sprays;
static void sprayAt(uintptr_t v, double x, double y, double z, double k) {
    static uintptr_t fS = api->find_object("Function", "SpawnSystemAtLocation", "NiagaraFunctionLibrary"), cdo = api->find_object("NiagaraFunctionLibrary", "Default__NiagaraFunctionLibrary", "/Script/Niagara");
    static const std::wstring path = L"/Game/Particles/Environment/Water/NS_WaterSpray_Point.NS_WaterSpray_Point";
    if (!fS || !cdo || k <= 0.02 || sprays.size() >= 28 || !softload::ready(v, {path})) return;
    const uintptr_t sys = softload::resident(path); if (!sys) return;
    alignas(16) unsigned char p[0x100] = {0}; const double sc = 0.25 + 2 * (std::min)(k, 2.5), loc[3] = {x, y, z}, one[3] = {sc, sc, sc};
    memcpy(p + off(fS, "WorldContextObject"), &v, 8); memcpy(p + off(fS, "SystemTemplate"), &sys, 8); memcpy(p + off(fS, "Location"), loc, 24); memcpy(p + off(fS, "Scale"), one, 24);
    for (const char* b : {"bAutoDestroy", "bAutoActivate", "bPreCullCheck"}) if (const int o = off(fS, b); o >= 0) p[o] = 1;
    api->process_event(cdo, fS, p);
    if (const uintptr_t c = get<uintptr_t>((uintptr_t)p + off(fS, "ReturnValue"))) sprays.push_back({refOf(c), now_s + 0.25 + 0.5 * k});
}
#include "heli_water.hpp"
static void waterFx() {
    static uintptr_t fOff = api->find_object("Function", "Deactivate", "ActorComponent"), fCL = api->find_object("Function", "K2_GetComponentLocation", "SceneComponent");
    for (size_t i = 0; i < sprays.size();) { const bool live = alive(sprays[i].c); if (live && now_s < sprays[i].stop) { i++; continue; } if (live && fOff) api->process_event(sprays[i].c.o, fOff, nullptr); sprays.erase(sprays.begin() + i); }
    seaApi.find(); jetsTick();
    if (wetStates.size() > 64) wetStates.clear();
    V cam, right; if (!fCL || !cameraAt(&cam, &right)) return;
    for (auto& kv : crafts) {
        Craft& h = kv.second; if (!alive(h.v) || now_s < h.nextWash) continue;
        const V loc = vec(h.v.o, fLoc); const double sea = seaAt(loc);
        if (loc.z - sea > 2500 || loc.z - sea < -600 || len(loc - cam) > 40000) { h.nextWash = now_s + 0.2; continue; }
        WetState& s = wetStates[h.v.o]; double g;
        if (now_s >= s.nextLand) { s.nextLand = now_s + 0.3; s.land = h.sub <= 0 && groundBelow(h.v.o, loc, &g) && g > sea - 20; }   // over land, a quay, a deck
        if (s.land) { s.seen = false; continue; }
        const V vel = vec(h.v.o, fVel); contactFx(h, loc, vel);
        if (now_s < h.nextWake) continue;
        h.nextWake = now_s + 0.12;
        const V f = vec(h.v.o, fFwd); double most = 0, reach = 0;
        for (auto& p : h.parts) {
            if ((p.role != R_MAIN && p.role != R_PROP) || !alive(p.c)) continue;
            const V c = vec(p.c.o, fCL);
            if (p.role == R_MAIN) {      // the downwash runs out along the surface: spray in a ring a little outside the disc
                const double k = washK(c.z - sea, 1700, h.spool), a = fmod(now_s * 7.77, 1.0) * 6.2832; if (k > most) most = k, reach = p.radius;
                for (int i = 0; i < 2 && k > 0.05; i++) { const double R = p.radius * (0.85 + 0.35 * fmod(now_s * 3.1 + i * 0.5, 1.0)), t = a + i * 3.1416; const double x = c.x + R * cos(t), y = c.y + R * sin(t); sprayAt(h.v.o, x, y, seaAt({x, y, sea}), 0.55 * k); }
            } else {                     // a propeller throws it back
                const double k = washK(c.z - p.radius - sea, 250, h.eng); if (0.6 * k > most) most = 0.6 * k, reach = 2 * p.radius;
                if (k > 0.1 && ((int)(now_s * 8) & 1)) { const V at = c - f * (p.radius + 150 * k); sprayAt(h.v.o, at.x, at.y, seaAt(at), 0.35 * k); }
            }
        }
        // the ring of foam under a low hover, one every 0.7 s: the sea has 32 wake places for everyone
        double lz; if (seaApi.ring && most > 0.15 && hypot(vel.x, vel.y) < 1500 && now_s >= s.nextWashRing && !flight::lakeAt(loc, &lz)) { s.nextWashRing = now_s + 0.7; seaApi.ring(loc.x, loc.y, 150 + 900 * most, clampd(1.2 * reach, 300, 1500)); }
    }
}
#ifdef HELI_SELFTEST
static int cabinTest() {
    const Cabin c{true, -290, 220, 0, 150, 3800, 40, ""};
    if (aisleSpot(c, 1e6).x != 220 || aisleSpot(c, -120).x != -120 || aisleSpot(c, -900).x != -290) return 1;
    for (double x : {1e6, 0.0, -900.0}) { V p = aisleSpot(c, x); p.z += 90; if (!inCabin(c, p)) return 2; }   // whoever was put there is not put there again
    { const std::vector<Ref> pcs{{1, 10}, {2, 20}, {3, 30}}; auto yes = [](const Ref&) { return true; };   // the guest's controller is found first: the own one is still the own one
      if (ownOf(pcs, yes, [](const Ref& r) { return r.o == 20; }).o != 20 || ownOf(pcs, yes, [](const Ref&) { return false; }).o || ownOf(pcs, [](const Ref& r) { return r.o != 20; }, [](const Ref& r) { return r.o == 20; }).o) return 7; }
    if (inCabin(c, {300, -330, 90}) || inCabin(c, {0, 0, 90}) || inCabin(c, {-600, 0, 240})) return 3;          // beside it on the ground, under it, left behind by it
    if (shareOf(3800, 3800) != 1 || shareOf(0, 3800) != 1 || shareOf(350, 0) != 1 || fabs(shareOf(350, 10800) - 0.0324) > 0.001 || shareOf(1e6, 230) != 3) return 4;
    if (fabs(liftShare(1) - 1) > 1e-9 || liftShare(0.09) > 0.21 || liftShare(1.26) < 1.15) return 5;
    if (washK(300, 1700, 1) <= washK(900, 1700, 1) || washK(1800, 1700, 1) != 0 || washK(300, 1700, 0) != 0) return 6;
    return 0;
}
#endif
