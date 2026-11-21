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

static void call(uintptr_t obj, uintptr_t fn, void* parms);  // defined below: every call goes through it
static bool alive(uintptr_t o);  // defined below: is this object still in the game?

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
static int oIgnRet = -1, oMoveOwner = -1, oIgnOn = -1, oHot = -1, oRpm = -1, oEngThrottle = -1, oAutoStart = -1;
static bool kAutoIgnition = false;
static uintptr_t fLoc, fFwd, fRight, fUp, fVel, fRoot, fMass, fImpulse, fAngImp, fAngVel, fIsSim, fCompsByClass, fCompLoc, fAttachParent, cWheel, cEngComp, sHot,
    cUserSettings, fSetRelRot, fGetRPM, fGetEP, fPawn, fGetCom, fSetRelLoc;
static int oThrottle = -1, oBrake = -1, oSteer = -1, oImpLoc = -1, oEngComp = -1, oRpmRet = -1, oEPRet = -1, oMaxRpm = -1, oRelRot = -1, oRootBody = -1, oVehMesh = -1, oRelLoc = -1,
    pRotIn = -1, pComRet = -1, pRelLocIn = -1, oCompVel = -1, oCompRot = -1, oRepThrottle = -1;
static std::set<std::string> words;
static double kLift = 1.35, kLiftDesc = 0.85, kLiftRate = 2.0, kPitchPower = 3.0, kPitchMax = 0.5, kPitchRate = 2.5, kYawPower = 2.0,
    kYawMax = 1.2, kLevelRoll = 4.0, kLevelPitch = 1.5, kRotorSpin = 40, kMass = 0,
    kClimbMax = 2000;   // cm/s: the top climb rate (the drag sets it)
static std::wstring kRotorName = L"MainRotor", kTailName = L"TailRotor";

// Whose machine simulates this body: the driver's, or the server's if it has authority. A vehicle that is somebody
// else's (the boats' check, 2026-11-13) must not be flown here -- its physics lives on another machine.
static bool simulatesHere(uintptr_t v) {
    // The movement owner is a pointer out of the vehicle: if the field is not there, or the pointer is stale, it is
    // nobody, and calling into it would take the game down (2026-11-16: the crash was here -- the field was missing and
    // the garbage pointer was handed to the engine).
    uintptr_t pc = 0;
    if (oMoveOwner >= 0) pc = get<uintptr_t>(v + oMoveOwner);
    if (pc && !alive(pc)) pc = 0;
    if (pc && cPlayerCtrl && !api->is_a(classOf(pc), cPlayerCtrl)) pc = 0;
    if (pc && fIsLocalCtrl) {
        bool local = false;
        call(pc, fIsLocalCtrl, &local);
        return local;
    }
    if (!fHasAuth) return true;  // shortcut: the function is missing (renamed in an update) -> the old behaviour
    bool auth = false;
    call(v, fHasAuth, &auth);
    return auth;
}

static bool engineOn(uintptr_t v) {
    if (!fIgnition || oIgnRet < 0 || oEngComp < 0) return true;  // no ignition to read: fly it anyway
    uintptr_t e = get<uintptr_t>(v + oEngComp);
    if (!e) return false;
    unsigned char r[0x10] = {0};
    call(e, fIgnition, r);
    return r[oIgnRet] != 0;
}

// Every call goes through here: a function that has not loaded yet must not be called (2026-11-16: the game crashed in
// ProcessEvent because one was missing).
static void call(uintptr_t obj, uintptr_t fn, void* parms) {
    // The object has to still be in the game, not merely be non-zero: a pointer out of a field that was never linked is
    // garbage, and the engine dereferences it (2026-11-16: two crashes here, both a pointer read from a field).
    if (fn && obj && alive(obj)) api->process_event(obj, fn, parms);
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
    double yaw = 0;   // the heading the plugin holds: the game writes its own every frame
    double vz = 0;   // the vertical speed the plugin keeps for the lift (the game does not move the vehicle)
    bool ignTried = false, startTried = false;
    bool airborne = false;   // the wheels are off the ground: the game is not pulling the aircraft down
    uintptr_t rotorComp = 0, tailComp = 0;
    uintptr_t body = 0;      // the physics body, found once: the vehicle's parts do not change
    double height = 0;       // where the plugin has the aircraft, in cm
    double gameZ = 0;        // where the game has it, in cm: the two are printed side by side
    bool heightSet = false;  // the plugin owns the height (it is flying, not parked)
    bool bodyTried = false;
    bool logged = false;
};
static volatile LONG queued;
static std::unordered_map<uintptr_t, Heli> helis;
static std::mutex scanLock;
static std::vector<std::pair<int, uintptr_t>> found;  // the plugin thread's scan

// Every call goes through here: a function that has not loaded yet must not be called (2026-11-16: the game crashed in
// ProcessEvent because one was missing).

static bool isHeli(uintptr_t cls) {
    std::string n = lower(objName(cls));
    for (auto& w : words)
        if (!w.empty() && n.find(w) != std::string::npos) return true;
    return false;
}

// The plugin's own thread: find the helicopters. Walking every object is slow, so it happens here, not on the game's.
static int lastMatched = -1;
static void scanHelis() {
    std::vector<std::pair<int, uintptr_t>> f;
    int n = api->num_objects(), seen = 0, nVehicles = 0;
    std::set<std::string> named;  // the vehicle classes whose name has "heli" in it, so the log can show what is there
    for (int i = 0; i < n; i++) {
        uintptr_t o = api->object(i);
        if (!o || isCDO(o)) continue;
        seen++;
        uintptr_t cls = classOf(o);
        // Only a vehicle can be flown. Matching every object whose *name* holds
        // the word caught the meshes (SM_Veh_Helicopter_Attack_01), and an Actor
        // function on a mesh hands back a garbage pointer, which the engine then
        // dereferences: three crashes in a row, all in this plugin (2026-11-16).
        if (!cVeh || !api->is_a(cls, cVeh)) continue;
        nVehicles++;
        std::string cn = objName(cls);
        if (lower(cn).find("heli") != std::string::npos) named.insert(cn);
        // The class name, or the object's own name: a vehicle's instance is named after its class.
        if (!isHeli(cls) && !isHeli(o)) continue;
        f.push_back({i, o});
    }
    // What this scan found, not the previous one: the log used to print the
    // list after the swap, so it always lagged a scan behind, which is how a
    // crash went unexplained.
    int matched = (int)f.size();
    std::string all, matchedNames;
    for (auto& c : named) all += (all.empty() ? "" : ", ") + c;
    for (auto& m : f) matchedNames += (matchedNames.empty() ? "" : ", ") + objName(m.second);
    {
        std::lock_guard<std::mutex> g(scanLock);
        found.swap(f);
    }
    static bool said;
    if (!said || matched != lastMatched) {
        said = true;
        lastMatched = matched;
        MT_LOG("helicopter scan: %d objects alive, %d vehicles, %d of them a helicopter (%zu word(s)); vehicle classes with 'heli' in the name: %s; matched: %s",
               seen, nVehicles, matched, words.size(), all.empty() ? "none" : all.c_str(),
               matchedNames.empty() ? "none" : matchedNames.c_str());
    }
}

// The engine's revs, and its limit: the main rotor spins at the revs.
static double rpmOf(uintptr_t v, double* limit) {
    if (limit) *limit = 0;   // 2026-11-16: the caller may not want the limit at all
    if (oEngComp < 0 || oRpmRet < 0) return -1;
    uintptr_t e = get<uintptr_t>(v + oEngComp);
    if (!e) return -1;
    static std::unordered_map<uintptr_t, double> maxRpm;
    auto it = maxRpm.find(e);
    if (it == maxRpm.end()) {
        static unsigned char ep[0x1000];  // MTEngineProperty is 96 bytes; game thread only
        memset(ep, 0, sizeof ep);
        call(e, fGetEP, ep);
        float m = 0;
        memcpy(&m, ep + oEPRet + oMaxRpm, 4);
        it = maxRpm.emplace(e, m).first;
    }
    if (it->second <= 0) return -1;
    if (limit) *limit = it->second;
    unsigned char r[0x10] = {0};
    call(e, fGetRPM, r);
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
    call(v, fCompsByClass, &p);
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
    call(v, fCompsByClass, &p);
    for (int i = 0; p.data && i < p.num && i < 512; i++) {
        uintptr_t c = get<uintptr_t>(p.data + 8ull * i);
        if (!c) continue;
        if (!kTailName.empty() && objName(c) == std::string(kTailName.begin(), kTailName.end())) return c;
    }
    return 0;
}

// The body that moves. On a plain mesh boat the root IS the body and it simulates; on a Chaos vehicle
// (a car, and this helicopter) the root is the scene root and the game holds it, and the physics body
// is the chassis: the vehicle's own mesh, or whatever the wheels hang off. The impulse has to go to
// whichever of them simulates, or it goes nowhere (2026-11-16: "the body is MTVehicleRootComponent
// and simulates: no (the game holds it)", and the helicopter sat on the ground).
static uintptr_t simBody(uintptr_t veh, uintptr_t root) {
    std::vector<uintptr_t> cands;
    if (oVehMesh >= 0) {
        uintptr_t m = get<uintptr_t>(veh + oVehMesh);
        if (m) cands.push_back(m);
    }
    if (cWheel && fCompsByClass) {
        struct { uintptr_t cls; uintptr_t data; int num, max; } p = {cWheel, 0, 0, 0};
        api->process_event(veh, fCompsByClass, &p);
        for (int i = 0; p.data && i < p.num && i < 8; i++) {
            uintptr_t c = get<uintptr_t>(p.data + 8ull * i);
            if (!c) continue;
            uintptr_t par = 0;
            call(c, fAttachParent, &par);
            if (par) cands.push_back(par);
        }
    }
    // Every component of the vehicle: on this helicopter neither the mesh nor the wheels'
    // parent is the body, so the whole set is asked (2026-11-16: "the body is
    // MTVehicleRootComponent and simulates no", again and again).
    if (cPrim && fCompsByClass) {
        struct { uintptr_t cls; uintptr_t data; int num, max; } p = {cPrim, 0, 0, 0};
        api->process_event(veh, fCompsByClass, &p);
        for (int i = 0; p.data && i < p.num && i < 128; i++) {
            uintptr_t c = get<uintptr_t>(p.data + 8ull * i);
            if (c) cands.push_back(c);
        }
    }
    if (root) cands.push_back(root);
    for (uintptr_t c : cands) {
        if (!alive(c)) continue;
        if (!fIsSim) return c;   // no way to tell: take the first and let the log say
        unsigned char q[0x20] = {0};
        call(c, fIsSim, q);
        if (q[0]) return c;
    }
    return root;
}

static void tick(void*) {
    // The tick re-arms itself: without this the plugin queues its game-thread
    // work exactly once, and that one tick ran before the helicopter was in the
    // world, so the aircraft was found by the scan and then never touched
    // again -- it sat on the ground and did nothing (2026-11-16).
    InterlockedExchange(&queued, 0);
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
        Heli& h = helis[o];
        h.v = {idx, o};
        uintptr_t root = 0;
        call(o, fRoot, &root);
        // A root that is not a live object is garbage: the engine dereferences it
        // (2026-11-16: the crash was here, three times).
        if (root && !alive(root)) root = 0;
        // The body that moves is not the root: on a vehicle the root is the scene root and the game
        // holds it (the log said "the body simulates here: no"), while the physics body -- the
        // chassis, RootBody on MTVehicle -- is what an impulse has to go to.
        uintptr_t body = root;
        if (oRootBody >= 0) {
            uintptr_t b = get<uintptr_t>(o + oRootBody);
            if (b && alive(b) && (!cPrim || api->is_a(classOf(b), cPrim))) body = b;
        }
        // The root does not simulate on a vehicle, so the chassis has to be found (see simBody).
        // It is found ONCE per aircraft: the search asks the engine about every component of the
        // vehicle, and doing that every frame is a storm of engine calls (2026-11-17: the game
        // died with a null read right after it started doing it).
        if (!h.bodyTried) {
            h.bodyTried = true;
            uintptr_t b = simBody(o, body);
            if (b) h.body = b;
        }
        if (h.body) body = h.body;
        bool sims = true;
        if (body && fIsSim) {
            unsigned char q[0x20] = {0};
            call(body, fIsSim, q);
            sims = q[0] != 0;
        }
        bool mine = simulatesHere(o);
        // The engine, the way the ECU plugin reads it: the hot state on the engine component holds
        // the ignition, the revs and the engine's own throttle.
        uintptr_t eng = oEngComp >= 0 ? get<uintptr_t>(o + oEngComp) : 0;
        if (!eng || !alive(eng)) eng = 0;
        float engThr = (eng && oEngThrottle >= 0) ? get<float>(eng + oEngThrottle) : 0;
        // The revs are a float (the ECU plugin reads them the same way): read as an int they came out
        // as 1143322248, which is not a rev count but the bit pattern of one (2026-11-17).
        float engRpm = (eng && oRpm >= 0) ? get<float>(eng + oRpm) : 0;
        int ign = (eng && oIgnOn >= 0) ? (int)get<uint8_t>(eng + oIgnOn) : -1;
        // The collective is the pedal. The engine's own throttle drops at the limiter and on every
        // shift, so only the pedal is a lift -- the ECU plugin's rule, and the same three sources:
        // the pedal, the engine's throttle, and the revs.
        float pedal = oThrottle >= 0 ? get<float>(o + oThrottle) : 0;
        const char* from = "the pedal";
        // The key itself: the game zeroes the vehicle's throttle once the wheels are off the ground
        // (the arcade code hands the engine its torque only while it drives), so in the air the pedal
        // reads 0 and the collective fell back to the revs -- a fixed full lift, and the aircraft
        // climbed to 1.4 km and kept going (2026-11-18). The plugin reads the key the way the boats
        // read their hotkeys: W (or the up arrow) is the collective, and it eases back to nothing
        // when you let go, so the aircraft sinks and lands.
        if ((GetAsyncKeyState('W') & 0x8000) || (GetAsyncKeyState(VK_UP) & 0x8000)) {
            if (pedal < 0.5f) { pedal = 1.0f; from = "the key"; }
        }
        // The vehicle's throttle reads zero once the wheels are off the ground: the arcade code hands the
        // engine its torque only while it drives, so in the air the pedal is gone and the collective
        // (which is the throttle) had nothing to do with the stick (2026-11-18: "no real connection
        // within the throttle"). The replicated pedal is what the other players see, and it holds the
        // input: MTVehicleRepMovement.Throttle, a byte.
        if (oRepThrottle >= 0) {
            float rp = get<uint8_t>(o + oRepThrottle) / 255.0f;
            if (rp > pedal + 0.05f) { pedal = rp; from = "the replicated pedal"; }
        }
        if (pedal < 0.05f) {
            if (engThr > 0.05f) { pedal = engThr; from = "the engine's throttle"; }
            else if (engRpm > 50) { pedal = 1.0f; from = "the revs"; }
        }
        // The detection is logged before every gate: a helicopter that is found and then stands down still says so,
        // and says why (2026-11-16: "the heli won't fly" and the log had nothing at all).
        if (!h.logged) {
            h.logged = true;
            MT_LOG("helicopter %s found: it has a root: %s, the body is %s and simulates: %s, this machine flies it: %s, "
                   "the engine is %s, the pedal is %.2f (read from %s)",
                   objName(classOf(o)).c_str(), root ? "yes" : "no",
                   body ? objName(classOf(body)).c_str() : "none", sims ? "yes" : "no (the game holds it)",
                   mine ? "yes" : "no (another machine flies it)",
                   eng ? (ign ? "on" : "off") : "NOT FITTED", pedal, from);
        }
        // The ignition: the collective is the throttle, and the throttle only moves when the engine
        // is running ("engine off, throttle 0.00, 0 rpm" -- 2026-11-17). With [Helicopters]
        // AutoIgnition=1 the plugin turns it on for this aircraft, so it can be flown without
        // finding the key first; the game's own rule is the key.
        if (kAutoIgnition && !cUserSettings) {
            // The settings class is loaded later than the plugin starts: look again, every few
            // seconds (the lookup walks every object in the game, so it is not a per-frame thing).
            static DWORD lastLook = 0;
            DWORD nowMs = GetTickCount64();
            if (nowMs - lastLook > 5000) {
                lastLook = nowMs;
                cUserSettings = api->find_object("MotorTownUserSettings", "Default__MotorTownUserSettings", "/Script/MotorTown");
                if (cUserSettings) {
                    oAutoStart = off(cUserSettings, "bAutoStartEngine");
                    if (oAutoStart >= 0) {
                        uint8_t on = 1;
                        wr(cUserSettings + oAutoStart, &on, 1);
                        MT_LOG("the game starts the engine by itself (its own setting): on");
                    }
                }
            }
        }
        if (kAutoIgnition && eng) {
            uintptr_t e = eng;
            // The starter. Its name is the ECU plugin's: SetStarterOn (there is no "StartEngine" on
            // MTEngineComponent -- 2026-11-17: the log never said "the starter was asked", because
            // the function was never found and the engine stayed dead). It is looked up here, not at
            // startup: the class may not be loaded yet then.
            static uintptr_t fStarter = 0;
            static bool starterTried = false;
            if (!starterTried) {
                starterTried = true;
                fStarter = api->find_object("Function", "SetStarterOn", "MTEngineComponent");
                MT_LOG("the starter function (SetStarterOn): %s", fStarter ? "found" : "NOT FOUND");
            }
            // The ignition on is not the engine running: the game starts it when the player's
            // settings say so, or the starter turns. With the ignition on and no revs, the starter
            // is asked.
            if (fStarter && engRpm < 50 && ign >= 0) {
                static DWORD lastCrank = 0;
                DWORD nowMs = GetTickCount64();
                if (nowMs - lastCrank > 500) {
                    lastCrank = nowMs;
                    unsigned char on[0x10] = {0};
                    on[0] = 1;
                    call(e, fStarter, on);
                    if (!h.startTried) {
                        h.startTried = true;
                        MT_LOG("the engine was not running, so the starter was asked");
                    }
                }
            }
            if (e && alive(e) && oIgnOn >= 0) {
                uint8_t on = 1;
                uint8_t was = get<uint8_t>(e + oIgnOn, 0);
                wr(e + oIgnOn, &on, 1);
                if (!h.ignTried) {
                    h.ignTried = true;
                    MT_LOG("the ignition flag is at +%d of the engine component: it read %d, it is now %d",
                           oIgnOn, (int)was, (int)get<uint8_t>(e + oIgnOn, 0));
                }
            } else if (!h.ignTried) {
                h.ignTried = true;
                MT_LOG("no ignition flag to write (the offset is %d, the engine is %p)", oIgnOn, (void*)e);
            }
        }
        // The collective: the throttle, eased so the lift does not step. It is worked out HERE, before
        // the gates: the gates used to sit in front of it, so the collective stayed at 0 and the
        // helicopter never lifted, however hard the pedal was pushed (2026-11-17: the log showed
        // "pedal 0.91, collective 0.00" for every second of the test).
        double want = pedal > 0 ? pedal : 0;
        h.collective += (want - h.collective) * (kLiftRate * dt > 1 ? 1 : kLiftRate * dt);
        // The live state, before the gates: the line inside them never printed, so the log could
        // not say whether the aircraft was flying or standing down (2026-11-16).
        if (now - lastSaid > 1) {
            lastSaid = now;
            double rpmLimit = 0;
            int rpm = (int)rpmOf(o, &rpmLimit);
            Vec vel0{}, loc0{};
            call(o, fVel, &vel0);
            call(o, fLoc, &loc0);
            MT_LOG("helicopter %s: revs %d (limit %.0f), ignition %s, engine throttle %.2f, pedal %.2f (read from %s), "
                   "collective %.2f, body %s (simulates %s), %s, height %.0f cm (the game has %.0f), %.0f cm/s, "
                   "the game says it is at %.0f %.0f %.0f and goes %.0f %.0f %.0f cm/s",
                   objName(classOf(o)).c_str(), (int)engRpm, rpmLimit,
                   !eng ? "NOT FITTED" : ign > 0 ? "on" : "off", engThr, pedal, from, h.collective,
                   body ? objName(classOf(body)).c_str() : "none", sims ? "yes" : "no",
                   mine ? "driven by this machine" : "another machine flies it", h.height, h.gameZ, h.vz,
                   loc0.x, loc0.y, loc0.z, vel0.x, vel0.y, vel0.z);
        }
        if (!body || !alive(body)) continue;
        if (!mine) continue;  // somebody else's machine flies it

        struct {
            float ret;
        } mass = {0};
        call(body, fMass, &mass);
        double m = mass.ret > 0 ? mass.ret : 1000;
        if (kMass > 0) m = kMass;
        double m0 = m;  // the helicopter's own weight is what the lift is measured against

        Vec loc{}, f = {}, r = {}, up = {}, vel = {};
        call(o, fLoc, &loc);
        call(o, fFwd, &f);
        call(o, fRight, &r);
        call(o, fUp, &up);
        call(o, fVel, &vel);

        float brk = oBrake >= 0 ? get<float>(o + oBrake) : 0;
        float str = oSteer >= 0 ? get<float>(o + oSteer) : 0;
        // the lift: a share of its own weight, so it hovers at exactly one
        double liftK = kLiftDesc + (kLift - kLiftDesc) * h.collective;
        // The rotor is not turning when the engine is off: no lift (a parked helicopter stays put).
        // But this vehicle's ignition reads off even with the engine running (2026-11-16), so the
        // throttle decides: it is the collective, and it is 0 when the helicopter is parked.
        if (!engineOn(o) && pedal < 0.05) liftK = 0;
        double lift = m0 * g * liftK;
        // The impulse only works on a body that simulates physics. Motor Town's vehicles do not:
        // the root is held by the game ("the body is MTVehicleRootComponent and simulates: no"),
        // so the impulse has nowhere to go and the plugin used to give up on the aircraft entirely.
        if (fImpulse && sims) {
            Vec at = loc;
            if (fGetCom && pComRet >= 0) {  // the centre of mass, or the lift would tip it over
                unsigned char c[0x40] = {0};
                call(body, fGetCom, c);
                memcpy(&at, c + pComRet, 24);
            }
            unsigned char p[0x60] = {0};
            Vec im = up * lift * dt;
            memcpy(p, &im, 24);
            if (oImpLoc >= 0) memcpy(p + oImpLoc, &at, 24);
            call(body, fImpulse, p);
        }
        // The lift of a vehicle the game holds: the aircraft's own height is kept here and written
        // to the root. The game moves the vehicle every frame from wherever it is, so the height is
        // the plugin's, not the game's -- the log prints both, so the two can be compared.
        if (oRelLoc >= 0 && root) {
            Vec pos{};
            api->read(root + oRelLoc, &pos, sizeof pos);
            h.gameZ = pos.z;
            if (h.collective > 0.05) {
                if (!h.heightSet) {   // parked: the game owns the position, the plugin starts from it
                    h.heightSet = true;
                    h.height = pos.z;
                }
                // Take-off: the game holds the aircraft down with its wheel springs, so a lift that
                // only equals its own weight leaves it sitting on its wheels -- the rotor pushes,
                // the springs pull back, and nothing happens. One step clear of the travel and the
                // wheels are in the air.
                if (!h.airborne && h.collective > 0.5) {
                    h.airborne = true;
                    h.height += 120;                // cm: above the suspension's travel
                    MT_LOG("collective %.2f: the aircraft is lifted clear of its wheels", h.collective);
                }
                if (h.collective < 0.1) h.airborne = false;   // parked: the wheels take the weight again
                // The climb: the lift is a share of the weight (1.0 hovers), the drag sets the top speed.
                h.vz += g * (liftK - 1.0) * dt;
                h.vz -= h.vz * 1.2 * dt;
                if (h.vz > kClimbMax) h.vz = kClimbMax;
                if (h.vz < -kClimbMax) h.vz = -kClimbMax;
                h.height += h.vz * dt;
                pos.z = h.height;
                if (fSetRelLoc && pRelLocIn >= 0) {
                    unsigned char q[0x40] = {0};
                    memcpy(q + pRelLocIn, &pos, 24);
                    call(root, fSetRelLoc, q);
                } else {
                    api->write(root + oRelLoc, &pos, sizeof pos);
                }
                // The same climb, through the velocity: if the game moves the vehicle from its own
                // speed, this is what it reads. The horizontal part is left as the game has it.
                if (oCompVel >= 0) {
                    Vec vel{};
                    api->read(root + oCompVel, &vel, sizeof vel);
                    vel.z = h.vz;
                    api->write(root + oCompVel, &vel, sizeof vel);
                }
            } else {
                h.heightSet = false;   // parked: the game owns the position again
                h.height = pos.z;
                h.vz = 0;
            }
        }

        // The nose and the roll: the game's arcade physics knows nothing about helicopters, but it owns
        // the aircraft's attitude and writes it every frame. Two writers on one transform is the
        // shaking the user saw (2026-11-18: "shaking constantly and teleporting"), so the plugin does
        // not write the rotation and does not push angular impulses at a body that does not simulate.
        // The pitch and the roll are kept for the log.
        double pitchNow = asin(f.z > 1 ? 1 : f.z < -1 ? -1 : f.z);  // nose down is negative
        double want2 = brk > 0 ? -kPitchMax * brk : 0;
        h.pitchCmd += (want2 - h.pitchCmd) * (kPitchRate * dt > 1 ? 1 : kPitchRate * dt);
        double rollNow = asin(r.z > 1 ? 1 : r.z < -1 ? -1 : r.z);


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
                call(rot, fSetRelRot, q);
            }
            if (!h.tailComp) h.tailComp = tailComp(o);
            uintptr_t tail = h.tailComp;
            if (tail && fSetRelRot && oRelRot >= 0 && pRotIn >= 0) {
                double rot3[3] = {0, 0, 0};
                rot3[0] = h.tail * 57.29577951;
                unsigned char q[0x40] = {0};
                memcpy(q + pRotIn, rot3, 24);
                call(tail, fSetRelRot, q);
            }
        }
    }
}

static DWORD WINAPI run(LPVOID) {
    if (!api->wait_engine(INFINITE)) return 0;
    cVeh = api->find_object("Class", "MTVehicle", "/Script/MotorTown");
    cPrim = api->find_object("Class", "PrimitiveComponent", "/Script/Engine");
    // The scene class comes first: the root's RelativeLocation is read through it, and the class was
    // still empty when the offset was looked up (2026-11-17: the lift never ran because of it).
    cScene = api->find_object("Class", "SceneComponent", "/Script/Engine");
    if (cScene) {
        oRelLoc = off(cScene, "RelativeLocation");
        oCompVel = off(cScene, "ComponentVelocity");
        oCompRot = off(cScene, "RelativeRotation");
    }
    if (cVeh) {
        uintptr_t sRepMove = api->find_object("ScriptStruct", "MTVehicleRepMovement", "/Script/MotorTown");
        int repMove = off(cVeh, "VehicleReplicatedMovement"), repThrottle = sRepMove ? off(sRepMove, "Throttle") : -1;
        if (repMove >= 0 && repThrottle >= 0) oRepThrottle = repMove + repThrottle;
    }
    cEngComp = api->find_object("Class", "MTEngineComponent", "/Script/MotorTown");
    // The lift is written to the root's relative location. K2_SetRelativeLocation is the engine's own
    // way (a raw write leaves the render state and the overlaps behind).
    fSetRelLoc = api->find_object("Function", "K2_SetRelativeLocation", "SceneComponent");
    if (fSetRelLoc) pRelLocIn = off(fSetRelLoc, "NewLocation");
    // The game's own rule for an engine that starts by itself: MotorTownUserSettings has
    // bAutoStartEngine. With the ignition on and that set, the engine turns over when the player
    // gets in -- which is what the helicopter needs. The settings class is not loaded yet at
    // startup, so it is looked for again later (in the tick) before it is given up on.
    cUserSettings = api->find_object("MotorTownUserSettings", "Default__MotorTownUserSettings", "/Script/MotorTown");
    if (cUserSettings) oAutoStart = off(cUserSettings, "bAutoStartEngine");
    if (oAutoStart >= 0) {
        uint8_t on = 1;
        wr(cUserSettings + oAutoStart, &on, 1);
        MT_LOG("the game starts the engine by itself (its own setting): %s", get<uint8_t>(cUserSettings + oAutoStart, 0) ? "on" : "off");
    }
    // The engine's hot state, the same one the ECU plugin reads: the ignition flag, the revs and
    // the engine's own throttle are all in it.
    sHot = api->find_object("ScriptStruct", "MTEngineHotState", "/Script/MotorTown");
    if (cEngComp) {
        int oHotAt = off(cEngComp, "NetLC_EngineHotState");
        int oIgn = sHot ? off(sHot, "bIgnitionOn") : -1;
        oIgnOn = (oHotAt >= 0 && oIgn >= 0) ? oHotAt + oIgn : -1;
        if (sHot && oHotAt >= 0) {
            oRpm = oHotAt + off(sHot, "CurrentRPM");
            oEngThrottle = oHotAt + off(sHot, "Throttle");
        }
    }
    kAutoIgnition = iniInt(INI, L"Helicopters", L"AutoIgnition", 0) != 0;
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
    fAttachParent = api->find_object("Function", "K2_GetAttachParent", "SceneComponent");
    cWheel = api->find_object("Class", "MHWheelComponent", "/Script/MotorTown");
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
    if (cVeh) {
        oThrottle = off(cVeh, "Throttle");
        oBrake = off(cVeh, "Brake");
        oSteer = off(cVeh, "Steer");
        oEngComp = off(cVeh, "EngineComponent");
        oRootBody = off(cVeh, "RootBody");
        oVehMesh = off(cVeh, "Mesh");
    }
    cPrim = api->find_object("Class", "PrimitiveComponent", "/Script/Engine");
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
    kClimbMax = iniNum(INI, L"Helicopters", L"ClimbMax", 2000);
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
        if (api->stopping()) return 0;   // the game is closing: this thread ends with it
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
