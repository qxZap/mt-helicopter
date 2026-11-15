// Helicopter -- a vehicle that flies, as plugins\mt_plugin_Helicopter.dll.
//
// The user, 2026-11-15 (through the Arini2 session): one simple helicopter. The vehicle itself is Arini2's -- a
// Kuda-based row (C0710_Helicopter) with a small low-poly body, the main and tail rotors as wheel parts and a bay
// next to the tug. This is the flight model.
//
//   collective  the throttle is the collective: hold it to climb, let it go to sink slowly, and somewhere in between
//               it hovers. The lift is a share of the helicopter's own weight (its mass, m0), so it does not matter
//               how heavy the vehicle is: at a lift of exactly its weight it hangs in the air.
//   attitude    the brake dips the nose (nose down -> the lift vector tips forward -> it flies forwards) and the nose
//               eases back up when you let go. The roll is levelled by itself, so it can be flown with a keyboard.
//   yaw         the steering yaws it.
//   landing     it lands on its skids: they are wheels, the game's own contact does the rest.
//   rotors      the main rotor spins about its vertical axis, from the engine's revs -- it cannot be a wheel, because
//               a wheel spins about the lateral axis. The tail rotor can be one.
//
// Settings: plugins\helicopter.ini, [General] Disabled; [Helicopters] Vehicles ("|"-separated class-name words),
// Lift (the lift at full collective, in its own weights: 1 hovers), LiftDesc (the lift at no collective), LiftRate
// (how fast the lift follows the collective, 1/s), PitchPower, PitchMax (rad), PitchRate (1/s), YawPower, YawMax
// (rad/s), LevelRoll (the auto-leveller), LevelPitch, RotorSpin (the main rotor's visual rpm at full), MainRotor
// (the component to spin), Mass (0 = the vehicle's own mass).
//
// shortcut: the flight model is the game's rigid body plus impulses -- it flies, it does not simulate a rotor.

#include <cmath>
#include <cstdio>
#include <mutex>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>
#include "../include/mt_plugin.hpp"

using namespace mt;

static const wchar_t* INI = L"helicopter.ini";
struct Vec {
    double x = 0, y = 0, z = 0;
    Vec operator+(const Vec& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec operator-(const Vec& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec operator*(double k) const { return {x * k, y * k, z * k}; }
    Vec operator/(double k) const { return {x / k, y / k, z / k}; }
    Vec operator-() const { return {-x, -y, -z}; }
};
static double dot(const Vec& a, const Vec& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static Vec cross(const Vec& a, const Vec& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
static double len(const Vec& a) { return sqrt(dot(a, a)); }

static uintptr_t cVeh, cPrim, cScene, gameplayCDO, cPlayerCtrl;
static uintptr_t fHasAuth, fIsLocalCtrl, fIgnition;
static int oIgnRet = -1, oMoveOwner = -1;
static uintptr_t fLoc, fFwd, fRight, fUp, fVel, fRoot, fMass, fImpulse, fAngImp, fAngVel, fIsSim, fCompsByClass, fCompLoc,
    fSetRelRot, fGetRPM, fGetEP, fPawn, fGetCom;
static int oThrottle = -1, oBrake = -1, oSteer = -1, oImpLoc = -1, oEngComp = -1, oRpmRet = -1, oEPRet = -1, oMaxRpm = -1, oRelRot = -1,
    pRotIn = -1, pComRet = -1;
static std::set<std::string> words;
static double kLift = 1.35, kLiftDesc = 0.85, kLiftRate = 2.0, kPitchPower = 3.0, kPitchMax = 0.5, kPitchRate = 2.5, kYawPower = 2.0,
    kYawMax = 1.2, kLevelRoll = 4.0, kLevelPitch = 1.5, kRotorSpin = 40, kMass = 0;
static std::wstring kRotorName = L"MainRotor", kTailName = L"TailRotor";

// Whose machine simulates this body: the driver's, or the server's if it has authority. A vehicle that is somebody
// else's (the boats' check, 2026-11-13) must not be flown here -- its physics lives on another machine.
static bool simulatesHere(uintptr_t v) {
    uintptr_t pc = oMoveOwner >= 0 ? get<uintptr_t>(v + oMoveOwner) : 0;
    if (pc && cPlayerCtrl && !api->is_a(classOf(pc), cPlayerCtrl)) pc = 0;
    if (pc && fIsLocalCtrl) {
        bool local = false;
        api->process_event(pc, fIsLocalCtrl, &local);
        return local;
    }
    if (!fHasAuth) return true;  // shortcut: the function is missing (renamed in an update) -> the old behaviour
    bool auth = false;
    api->process_event(v, fHasAuth, &auth);
    return auth;
}

static bool engineOn(uintptr_t v) {
    if (!fIgnition || oIgnRet < 0 || oEngComp < 0) return true;  // no ignition to read: fly it anyway
    uintptr_t e = get<uintptr_t>(v + oEngComp);
    if (!e) return false;
    unsigned char r[0x10] = {0};
    api->process_event(e, fIgnition, r);
    return r[oIgnRet] != 0;
}

static bool alive(uintptr_t o) {
    if (!o) return false;
    int i = get<int>(o + L().obj_index, -1);
    return i >= 0 && api->object(i) == o;
}
static std::string lower(std::string s) {
    for (auto& c : s) c = (char)tolower((unsigned char)c);
    return s;
}

struct Ref {
    int idx = -1;
    uintptr_t o = 0;
    bool ok() const { return o && api->object(idx) == o; }
};

// One helicopter's state: the collective it is at, the nose it is holding, and the main rotor's angle.
struct Heli {
    Ref v;
    double collective = 0, pitchCmd = 0, rotor = 0, tail = 0;
    uintptr_t rotorComp = 0, tailComp = 0;
    bool logged = false;
};
static volatile LONG queued;
static std::unordered_map<uintptr_t, Heli> helis;
static std::mutex scanLock;
static std::vector<std::pair<int, uintptr_t>> found;  // the plugin thread's scan

static bool isHeli(uintptr_t cls) {
    std::string n = lower(objName(cls));
    for (auto& w : words)
        if (!w.empty() && n.find(w) != std::string::npos) return true;
    return false;
}

// The plugin's own thread: find the helicopters. Walking every object is slow, so it happens here, not on the game's.
static void scanHelis() {
    std::vector<std::pair<int, uintptr_t>> f;
    for (int i = 0, n = api->num_objects(); i < n; i++) {
        uintptr_t o = api->object(i);
        if (!o || isCDO(o)) continue;
        if (!isHeli(classOf(o))) continue;
        f.push_back({i, o});
    }
    std::lock_guard<std::mutex> g(scanLock);
    found.swap(f);
}

// The engine's revs, and its limit: the main rotor spins at the revs.
static double rpmOf(uintptr_t v, double* limit) {
    *limit = 0;
    if (oEngComp < 0 || oRpmRet < 0) return -1;
    uintptr_t e = get<uintptr_t>(v + oEngComp);
    if (!e) return -1;
    static std::unordered_map<uintptr_t, double> maxRpm;
    auto it = maxRpm.find(e);
    if (it == maxRpm.end()) {
        static unsigned char ep[0x1000];  // MTEngineProperty is 96 bytes; game thread only
        memset(ep, 0, sizeof ep);
        api->process_event(e, fGetEP, ep);
        float m = 0;
        memcpy(&m, ep + oEPRet + oMaxRpm, 4);
        it = maxRpm.emplace(e, m).first;
    }
    if (it->second <= 0) return -1;
    *limit = it->second;
    unsigned char r[0x10] = {0};
    api->process_event(e, fGetRPM, r);
    float rpm = 0;
    memcpy(&rpm, r + oRpmRet, 4);
    return rpm;
}

// A rotor by name: the main one is spun about its vertical axis (UE's yaw), the tail one about its own Y axis (UE's
// pitch).
static uintptr_t rotorComp(uintptr_t v) {
    if (!fCompsByClass || !cScene) return 0;
    struct {
        uintptr_t cls;
        uintptr_t data;
        int num, max;
    } p = {cScene, 0, 0, 0};
    api->process_event(v, fCompsByClass, &p);
    for (int i = 0; p.data && i < p.num && i < 512; i++) {
        uintptr_t c = get<uintptr_t>(p.data + 8ull * i);
        if (!c) continue;
        std::string n = objName(c);
        if (n == std::string(kRotorName.begin(), kRotorName.end())) return c;
    }
    return 0;
}

static uintptr_t tailComp(uintptr_t v) {
    if (!fCompsByClass || !cScene) return 0;
    struct {
        uintptr_t cls;
        uintptr_t data;
        int num, max;
    } p = {cScene, 0, 0, 0};
    api->process_event(v, fCompsByClass, &p);
    for (int i = 0; p.data && i < p.num && i < 512; i++) {
        uintptr_t c = get<uintptr_t>(p.data + 8ull * i);
        if (!c) continue;
        if (!kTailName.empty() && objName(c) == std::string(kTailName.begin(), kTailName.end())) return c;
    }
    return 0;
}

static void tick(void*) {
    static double last;
    double now = GetTickCount64() / 1000.0;
    double dt = last > 0 ? now - last : 0.016;
    if (dt > 0.1) dt = 0.1;
    last = now;

    std::vector<std::pair<int, uintptr_t>> f;
    {
        std::lock_guard<std::mutex> g(scanLock);
        f = found;
    }
    const double g = 980;
    static double lastSaid = 0;
    for (auto& [idx, o] : f) {
        if (api->object(idx) != o) continue;  // gone since the scan
        uintptr_t root = 0;
        api->process_event(o, fRoot, &root);
        if (!root || !alive(root)) continue;
        struct {
            uintptr_t cls;
            uintptr_t data;
            int num, max;
        } sim = {cPrim, 0, 0, 0};
        bool sims = true;
        if (fIsSim) {
            unsigned char q[0x20] = {0};
            api->process_event(root, fIsSim, q);
            sims = q[0] != 0;
        }
        Heli& h = helis[o];
        h.v = {idx, o};
        if (!h.logged) {
            h.logged = true;
            bool mine = simulatesHere(o);
            MT_LOG("helicopter %s found: the body simulates here: %s, this machine flies it: %s, the engine is on: %s",
                   objName(classOf(o)).c_str(), sims ? "yes" : "no (the game holds it)", mine ? "yes" : "no (another machine flies it)",
                   engineOn(o) ? "yes" : "no");
        }  // the game holds it (a dealer, a parts screen): not flying
        if (!simulatesHere(o)) continue;  // somebody else's machine flies it

        struct {
            float ret;
        } mass = {0};
        api->process_event(root, fMass, &mass);
        double m = mass.ret > 0 ? mass.ret : 1000;
        if (kMass > 0) m = kMass;
        double m0 = m;  // the helicopter's own weight is what the lift is measured against

        Vec loc{}, f = {}, r = {}, up = {}, vel = {};
        api->process_event(o, fLoc, &loc);
        api->process_event(o, fFwd, &f);
        api->process_event(o, fRight, &r);
        api->process_event(o, fUp, &up);
        api->process_event(o, fVel, &vel);

        float thr = get<float>(o + oThrottle), brk = get<float>(o + oBrake), str = get<float>(o + oSteer);
        // the collective: the throttle, eased so the lift does not step
        double want = thr > 0 ? thr : 0;
        h.collective += (want - h.collective) * (kLiftRate * dt > 1 ? 1 : kLiftRate * dt);
        // the lift: a share of its own weight, so it hovers at exactly one
        double liftK = kLiftDesc + (kLift - kLiftDesc) * h.collective;
        if (!engineOn(o)) liftK = 0;  // the rotor is not turning: no lift (a parked helicopter stays put)
        double lift = m0 * g * liftK;
        if (fImpulse) {
            Vec at = loc;
            if (fGetCom && pComRet >= 0) {  // the centre of mass, or the lift would tip it over
                unsigned char c[0x40] = {0};
                api->process_event(root, fGetCom, c);
                memcpy(&at, c + pComRet, 24);
            }
            unsigned char p[0x60] = {0};
            Vec im = up * lift * dt;
            memcpy(p, &im, 24);
            if (oImpLoc >= 0) memcpy(p + oImpLoc, &at, 24);
            api->process_event(root, fImpulse, p);
        }

        // the nose: the brake dips it, and it eases back up when the brake is off
        double pitchNow = asin(f.z > 1 ? 1 : f.z < -1 ? -1 : f.z);  // nose down is negative
        double want2 = brk > 0 ? -kPitchMax * brk : 0;
        h.pitchCmd += (want2 - h.pitchCmd) * (kPitchRate * dt > 1 ? 1 : kPitchRate * dt);
        // the roll: levelled by itself, so it can be flown with a keyboard
        double rollNow = asin(r.z > 1 ? 1 : r.z < -1 ? -1 : r.z);
        if (fAngImp) {
            Vec dv{};
            // the pitch: a rate change about the right axis
            dv = dv + r * ((h.pitchCmd - pitchNow) * kPitchPower * dt);
            // the roll: back to level
            dv = dv + f * (-rollNow * kLevelRoll * dt);
            // the yaw: the steering, about the up axis
            double yaw = str * kYawMax;
            dv = dv + up * (yaw * dt);
            unsigned char q[0x40] = {0};
            memcpy(q, &dv, 24);
            q[32] = 1;  // bVelChange: a rate, not a torque
            api->process_event(root, fAngImp, q);
        }

        if (now - lastSaid > 1) {
            lastSaid = now;
            MT_LOG("helicopter %s: collective %.2f (throttle %.2f), nose %.1f deg, up %.0f cm/s, %d m up",
                   objName(classOf(o)).c_str(), h.collective, thr, pitchNow * 57.29577951, up.z, (int)(loc.z / 100));
        }
        // the rotors: the main one about its vertical axis (UE's yaw), the tail one about its own Y (UE's pitch)
        double limit = 0;
        double rpm = rpmOf(o, &limit);
        if (rpm >= 0 && limit > 0) {
            double share = rpm / limit;
            if (share > 1) share = 1;
            h.rotor += share * kRotorSpin * 6.28318 * dt;
            h.tail += share * kRotorSpin * 4.0 * 6.28318 * dt;  // the tail rotor turns faster
            if (!h.rotorComp) h.rotorComp = rotorComp(o);
            uintptr_t rot = h.rotorComp;
            if (rot && fSetRelRot && oRelRot >= 0 && pRotIn >= 0) {
                double rot3[3] = {0, 0, 0};  // pitch, yaw, roll in degrees
                rot3[1] = h.rotor * 57.29577951;
                unsigned char q[0x40] = {0};
                memcpy(q + pRotIn, rot3, 24);
                api->process_event(rot, fSetRelRot, q);
            }
            if (!h.tailComp) h.tailComp = tailComp(o);
            uintptr_t tail = h.tailComp;
            if (tail && fSetRelRot && oRelRot >= 0 && pRotIn >= 0) {
                double rot3[3] = {0, 0, 0};
                rot3[0] = h.tail * 57.29577951;
                unsigned char q[0x40] = {0};
                memcpy(q + pRotIn, rot3, 24);
                api->process_event(tail, fSetRelRot, q);
            }
        }
    }
}

static DWORD WINAPI run(LPVOID) {
    if (!api->wait_engine(INFINITE)) return 0;
    cVeh = api->find_object("Class", "MTVehicle", "/Script/MotorTown");
    cPrim = api->find_object("Class", "PrimitiveComponent", "/Script/Engine");
    cScene = api->find_object("Class", "SceneComponent", "/Script/Engine");
    fLoc = api->find_object("Function", "K2_GetActorLocation", "Actor");
    fFwd = api->find_object("Function", "GetActorForwardVector", "Actor");
    fRight = api->find_object("Function", "GetActorRightVector", "Actor");
    fUp = api->find_object("Function", "GetActorUpVector", "Actor");
    fVel = api->find_object("Function", "GetVelocity", "Actor");
    fRoot = api->find_object("Function", "K2_GetRootComponent", "Actor");
    fMass = api->find_object("Function", "GetMass", "PrimitiveComponent");
    fImpulse = api->find_object("Function", "AddImpulseAtLocation", "PrimitiveComponent");
    fAngImp = api->find_object("Function", "AddAngularImpulseInRadians", "PrimitiveComponent");
    fIsSim = api->find_object("Function", "IsSimulatingPhysics", "SceneComponent");
    fCompsByClass = api->find_object("Function", "K2_GetComponentsByClass", "Actor");
    fSetRelRot = api->find_object("Function", "SetRelativeRotation", "SceneComponent");
    fGetCom = api->find_object("Function", "GetCenterOfMass", "PrimitiveComponent");
    if (fGetCom) pComRet = off(fGetCom, "ReturnValue");
    fGetRPM = api->find_object("Function", "GetRPM", "MTEngineComponent");
    fGetEP = api->find_object("Function", "GetEngineProperty", "MTEngineComponent");
    gameplayCDO = api->find_object("GameplayStatics", "Default__GameplayStatics", "/Script/Engine");
    cPlayerCtrl = api->find_object("Class", "PlayerController", "/Script/Engine");
    fHasAuth = api->find_object("Function", "HasAuthority", "Actor");
    fIsLocalCtrl = api->find_object("Function", "IsLocalController", "Controller");
    fIgnition = api->find_object("Function", "IsIgnitionOn", "MTEngineComponent");
    if (fIgnition) oIgnRet = off(fIgnition, "ReturnValue");
    if (cVeh) oMoveOwner = off(cVeh, "Net_MovementOwnerPC");
    fPawn = api->find_object("Function", "GetPlayerPawn", "GameplayStatics");
    if (cVeh) { oThrottle = off(cVeh, "Throttle"); oBrake = off(cVeh, "Brake"); oSteer = off(cVeh, "Steer"); oEngComp = off(cVeh, "EngineComponent"); }
    if (fImpulse) oImpLoc = off(fImpulse, "Location");
    if (fGetRPM) oRpmRet = off(fGetRPM, "ReturnValue");
    if (fGetEP) oEPRet = off(fGetEP, "ReturnValue");
    if (uintptr_t sEP = api->find_object("ScriptStruct", "MTEngineProperty", "/Script/MotorTown")) oMaxRpm = off(sEP, "MaxRPM");
    if (fSetRelRot) { oRelRot = off(fSetRelRot, "RelativeRotation"); pRotIn = off(fSetRelRot, "NewRotation"); }

    // [Helicopters] Vehicles: the class-name words that mean "helicopter", "|" separated
    // The class-name words that mean "helicopter". The default is built in, so a server with no ini file of its own
    // still flies the helicopter (2026-11-15: the server had the dll but no ini, so it matched no class at all).
    std::wstring wlist = iniGet(INI, L"Helicopters", L"Vehicles");
    if (wlist.empty()) wlist = L"helicopter";
    iniSet(INI, L"Helicopters", L"Vehicles", wlist.c_str(), false);
    std::string all(wlist.begin(), wlist.end());
    size_t i = 0;
    while (i < all.size()) {
        size_t j = all.find('|', i);
        if (j == std::string::npos) j = all.size();
        std::string w = lower(all.substr(i, j - i));
        while (!w.empty() && (w.front() == ' ' || w.front() == '\t')) w.erase(w.begin());
        while (!w.empty() && (w.back() == ' ' || w.back() == '\t')) w.pop_back();
        if (!w.empty()) words.insert(w);
        i = j + 1;
    }
    kLift = iniNum(INI, L"Helicopters", L"Lift", 1.35);
    kLiftDesc = iniNum(INI, L"Helicopters", L"LiftDesc", 0.85);
    kLiftRate = iniNum(INI, L"Helicopters", L"LiftRate", 2.0);
    kPitchPower = iniNum(INI, L"Helicopters", L"PitchPower", 3.0);
    kPitchMax = iniNum(INI, L"Helicopters", L"PitchMax", 0.5);
    kPitchRate = iniNum(INI, L"Helicopters", L"PitchRate", 2.5);
    kYawPower = iniNum(INI, L"Helicopters", L"YawPower", 2.0);
    kYawMax = iniNum(INI, L"Helicopters", L"YawMax", 1.2);
    kLevelRoll = iniNum(INI, L"Helicopters", L"LevelRoll", 4.0);
    kRotorSpin = iniNum(INI, L"Helicopters", L"RotorSpin", 250);
    kMass = iniNum(INI, L"Helicopters", L"Mass", 0);
    std::wstring rn = iniGet(INI, L"Helicopters", L"MainRotor");
    if (!rn.empty()) kRotorName = rn;
    std::wstring tn = iniGet(INI, L"Helicopters", L"TailRotor");
    if (!tn.empty()) kTailName = tn;

    if (!cVeh || !fImpulse || !fAngImp || oThrottle < 0 || oBrake < 0 || oSteer < 0) {
        MT_LOG("FAILED: the vehicle or the physics functions were not found -- no helicopters");
        return 0;
    }
    MT_LOG("Helicopter ready: %zu class word(s), lift %.2f of its own weight at full collective, %.2f with none", words.size(),
           kLift, kLiftDesc);

    for (int beat = 0;; beat++) {
        if (beat % 60 == 0 && api->game_thread_ready()) scanHelis();
        if (api->game_thread_ready() && !InterlockedCompareExchange(&queued, 1, 0)) api->run_on_game_thread(tick, nullptr);
        Sleep(16);
    }
}

extern "C" __declspec(dllexport) int PluginInit(const MtApi* a) {
    if (!attach(a)) return 1;
    if (iniDisabled(INI)) return 0;
    DWORD t = 0;
    CreateThread(nullptr, 0, [](LPVOID p) -> DWORD { return run(p); }, nullptr, 0, nullptr);
    return 0;
}
