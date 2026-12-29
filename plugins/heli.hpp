// heli.hpp -- the Aircraft lab's flight module (24 Dec 2026): helicopters AND fixed-wing planes, a wind field, always-on
// flight instruments and a probe for the test harness. Header-only, namespace heli, entry heli::HeliInit(api); built alone
// as plugins\mt_plugin_AircraftLab.dll (heli_main.cpp, mt_loader\build_heli.bat -> out_heli\). Settings: plugins\aircraft.ini.
//
// The base is the boats plugin's model minus the water (the user, 20 Nov 2026: a floored tanker lifting off and driving over
// land "like a spaceship" is the feel): the game simulates the vehicle body as usual and this adds velocity-change impulses
// on the root once per game frame, so a 1 t plane and a 14 t airliner handle by the same numbers.
//
// HELICOPTER ([Helicopter], class names holding "helicopter")
//   25 Dec (air2, the user's review): Shift / Ctrl move the COLLECTIVE lever, which stays where it is left: the middle
//   (HOVER mark) holds the height, above it climbs, below it sinks; Space snaps it to hover. Lift is capped at LiftMax x
//   weight x rotor^2; the rotor idles at RotorIdle with the lever down and is at full speed from the hover mark up, so the
//   lever is also the rotor speed. W/S cyclic nose down/up, A/D yaw (with a matching bank), no key = level + hover brake.
//   Engine off: the rotor winds down over SpoolDown s and the lift with it. The gearbox is always held in NEUTRAL.
// PLANE ([Cessna], [Airliner], ... any section with Match= words; class names holding them)
//   air2: the throttle lever drives an engine model (idle .. full, spooling up/down over EngineUp/EngineDown s) that makes
//   the thrust, turns the propeller, sets the game's own Throttle (engine sound) and, on the ground, releases the brake:
//   Shift = more power rolls it, no W needed. The gearbox is always NEUTRAL (the wheels never drive). V = flaps 0/half/full.
//   Moving surfaces follow the inputs: components named Aileron_L/R, Elevator*, Rudder*, Flap_L/R (pivot on the hinge line,
//   +X forward), and the nose gear part steers with A/D on the ground.
//   Shift / Ctrl throttle lever up / down, W/S elevator (nose down / up), A/D ailerons (rudder is automatic: coordinated
//   turns, the nose weathervanes into the airflow), G landing gear (planes with gear parts), on the ground S = wheel brake
//   (the game's) and A/D steer the nose wheel (the game's). Lift = g (v/Vs)^2 x cn(alpha), cn linear to the stall angle,
//   then it drops (stall: the nose falls, the controls go soft, STALL on the HUD). Drag = g (v/Vs)^2 (Cd0 + Kind cn^2)
//   (+ GearDrag with the gear down); thrust = throttle x TW x g x (1 - v/Vprop), only with the engine running.
//   air12: no attitude limits. S / W command a pitch rate, A / D a roll rate, all in the body's axes: loops, rolls, inverted, knife
//   edge, stall turns. Hands off it keeps its path whatever way up it is; near level it settles level.
// WIND ([Wind]): one field for the whole map -- a base wind (from WindFromDeg, Speed m/s) + slow gusts + turbulence.
//   Planes fly on the airspeed (velocity minus wind); helicopters drift with it.
// WATER (air12): it floats on the share of FloatVolume (m^3) that is under against its whole mass, too little and it goes down; water
//   drags it hard, a wing under water lifts nothing. A propeller or rotor whose tip dips stops, each engine for itself; with all of
//   them under the engine is off until the aircraft is out of the water and is started again.
// KEYS (all in aircraft.ini [General]): yaw/rudder [ and ], flaps ;, gear K (air9), controls panel F1. While this machine's player
//   flies one, Shift / Ctrl / Space and those keys are swallowed from the game window (a window subclass, deck_ui.hpp's recipe)
//   so the game does not also act on them (Ctrl jumped). Exit and camera keys are never swallowed. GetAsyncKeyState still sees them.
// SOUND ([Sound]): synthesized by heli_sound.hpp (air9); the base truck's engine loops are muted while it plays.
// AIR9 (26 Dec): the game's pedals are replaced for our aircraft where the vehicle tick copies them into its physics state
//   (hookPedals): no handbrake, the lever is the engine's throttle, a parked empty aircraft is braked. Planes lose the
//   truck's own air drag (dropGameDrag). Gear key K.
// CAMERA: [Profile] Camera=x,y,z moves the CockpitCamera component at run time (calibration without a pak rebuild).
// HUD: while this machine's player flies one -- airspeed, altitude (sea and ground), vertical speed, heading, attitude,
//   throttle / rotor, gear, fuel, wind, STALL; [General] InfoKey (default N) toggles an info panel (AoA, slip, g, keys).
// PROBE: plugins\air_probe.cmd lines for the harness (dc_work/aircraft/air_probe.py): WHERE, ENTER <word>, ENGINE, THR x,
//   HOLD <key> <s>, VTP x y z yaw, TP x y z, STATE, GEAR, INFO. One command per file write; the file is deleted after.
//
// Multiplayer: only the machine that simulates the vehicle pushes it (the boats' simulatesHere rule) and only its driver's
// keys count. Gear and flaps reach the others through the vehicle's own state (shareLevers); control surfaces and wind are per machine.

#pragma once
#include <algorithm>
#include <array>
#include <map>
#include <cmath>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>
#include "../include/mt_plugin.hpp"
#include "../include/typing.hpp"
#include "../include/bt_weather.h"
#include "soft_load.hpp"
#include "garage_rule.hpp"
#ifdef HELI_SELFTEST
#define PANEL_SELFTEST
#endif
#include "bottom_panel.hpp"

namespace heli {
using namespace mt;

#ifdef FLIGHT_FRAMEWORK
static const wchar_t* INI = L"flight.ini";      // the player's settings; the aircraft are data: plugins\\flight\\*.ini (flight_data.hpp)
#else
static const wchar_t* INI = L"aircraft.ini";
#endif
static std::wstring SRC;                        // the mod's file a section is being read from, full path; empty = INI. Read only: a mod's data is never written to
static std::wstring srcGet(const wchar_t* sec, const wchar_t* key) {
    if (SRC.empty()) return iniGet(INI, sec, key);
    wchar_t b[2048]; const DWORD n = GetPrivateProfileStringW(sec, key, L"", b, 2048, SRC.c_str()); return std::wstring(b, n);
}
static double srcNum(const wchar_t* sec, const wchar_t* key, double def) {
    if (SRC.empty()) return iniNum(INI, sec, key, def);
    const std::wstring v = srcGet(sec, key); wchar_t* e = nullptr; const double d = wcstod(v.c_str(), &e); return !v.empty() && e && !*e ? d : def;
}
struct V { double x = 0, y = 0, z = 0; };
static V operator+(V a, V b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static V operator-(V a, V b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static V operator*(V a, double k) { return {a.x * k, a.y * k, a.z * k}; }
static double dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static V cross(V a, V b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
static double len(V a) { return sqrt(dot(a, a)); }
static V unit(V a) { double l = len(a); return l > 1e-9 ? a * (1 / l) : V{}; }
static double clampd(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }
static double smooth01(double t) { t = clampd(t, 0, 1); return t * t * (3 - 2 * t); }
static bool finite3(const V& a) { return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z); }
static const double D2R = 3.14159265358979 / 180, G = 980;

struct Ref { int idx = -1; uintptr_t o = 0; };
static bool alive(const Ref& r) { return r.o && api->object(r.idx) == r.o && !(get<uint32_t>(r.o + L().obj_flags) & 0x40000000u); }
static bool aliveObj(uintptr_t o) { if (!o) return false; int i = get<int>(o + L().obj_index, -1); return i >= 0 && api->object(i) == o; }
static Ref refOf(uintptr_t o) { return o ? Ref{get<int>(o + L().obj_index, -1), o} : Ref{}; }

// ---- settings ----
static std::vector<std::string> words;        // [Helicopter] Vehicles
static double kLiftMax = 1.6, kClimb = 1000, kDescend = 400, kAutoDescend = 300, kVzGain = 2.0, kPitchMax = 20, kBankMax = 12,
              kYawMax = 50, kAttGain = 3.0, kRateGain = 10.0, kDragLin = 0.02, kDragQuad = 5.0e-6, kSideDamp = 0.5,
              kHoverBrake = 0.6, kSpoolUp = 6, kSpoolDown = 12, kRunRpm = 300, kMainRpm = 190, kTailRpm = 380, kHeliComX = 1e9;
static double kSeaZ = -22374, kFloatDamp = 2.5, kFloatDrag = 0.6;
static double kWindFrom = 240, kWindSpeed = 2.5, kGust = 1.5, kGustPeriod = 23, kTurb = 0.4;
// air3 (25 Dec): keys the game binds nowhere (vanilla DefaultInput.ini; G = voice PTT, V = gear down / crane, Z = Interact2,
// C = change camera were all taken). Free letters are only K and N; the rest are OEM / function keys.
static int kInfoKey = VK_F1, kGearKey = 'K' /* air9: a letter the game never binds */, kFlapKey = VK_OEM_1 /* ; = a step down */, kFlapUpKey = VK_OEM_7 /* ' = a step up */, kLevelKey = 'N';   // , and . are the game's look left / right
static bool kSelfLevel = true;   // N, remembered in aircraft.ini: off = hands off nothing levels it, holds its height or stops its drift
static double kRotorIdle = 0.6, kCollRate = 0.45, kHeliCam[3] = {0, 0, 0};
#ifdef FLIGHT_FRAMEWORK
static double kHeliFloatSec = 0, kHeliEmpty = 0;
#else
static double kHeliFloatSec = 12, kHeliEmpty = 7135;
#endif
static double kHeliFloatVol = 0;   // m^3 of float volume; 0 = none (the Mi-8: it sinks)
static bool kHeliCamSet = false, kSwallowKeys = true, kGameThrottle = true;
static bool kHud = true;

struct Profile {   // one plane type: an aircraft.ini section
    std::string sec; std::vector<std::string> match;
    double vs = 85, tw = 0.45, vprop = 540, cd0 = 0.035, kind = 0.07, aStall = 15, a0 = 4, pitchRate = 55, rollRate = 110,
           yawK = 2.0, sideK = 1.2, gearDrag = 0, gearTime = 0, gearLift = 160, comX = 1e9, propRpm = 2300, thrRate = 0.5,
           noseUp = 90, mainUp = -90, doorOpen = 95, levelK = 0.8, trimK = 2.5, stallDrop = 0.45, gameDragK = 0.0045, pathK = 0.5, gameDragAir = 0.3, rotMax = 11;
    double idle = 0.22, engUp = 0.8, engDown = 1.0, floats = 0 /* float volume m^3, 0 = none */, ailDeg = 20, elevDeg = 20, rudDeg = 25, flapDeg = 32, steerDeg = 35, cam[3] = {0, 0, 0};
    // air18: the stick reaches the surfaces after ctlLag, the aircraft answers them after its own inertia (s); emptyKg = the known empty mass (0 = the lightest it was seen); floatSec = afloat this long, then it floods and goes down (0 = FloatVolume's rule)
    double ctlLag = 0.25, inertia = 0, emptyKg = 0, floatSec = 0;
    bool camSet = false;
    std::wstring lights;   // [Profile] Lights=x,y,z,kind;... (cm, 0 red 1 green 2 white 3 beacon): over navFor's
    // --- a section of a flight\\*.ini (flight_data.hpp) ---
    bool heli = false, data = false; std::unordered_map<std::string, std::string> alias;   // component name -> the part name roleOf knows
    std::vector<double> ht;                                  // a helicopter's own values of heliVars
    int sound = -2;                                          // -2 by type, -1 the vehicle's own engine sound, else snd's kind
    double band[2] = {0, 0}, wet0 = 0, hullDrag = 1, rpmIdle = 700, rpmFull = 0, box[6] = {0, 0, 0, 0, 0, 0};
    struct Needle { std::string comp, val; bool rel = false; std::vector<std::pair<double, double>> at; }; std::vector<Needle> needles;
    struct Widget { std::string name, kind, val; std::vector<double> n; std::wstring fmt; }; std::string screen; std::vector<Widget> widgets;
};
static std::vector<Profile> profiles;
static Profile heliP;   // air9: the helicopter's landing gear (the profile's gear fields only) and lights

// ---- engine and physics, found once ----
static uintptr_t cVeh, cPrim, cPlayerCtrl, fLoc, fRot, fFwd, fRight, fUp, fVel, fRoot, fMass, fImpulse, fAngImp, fAngVel, fIsSim, fWake,
    fSetRelRot, fSetRelLoc, fHasAuth, fIsLocalCtrl, fFrame, sysCDO, gsCDO, fGetPC, fTrace, fCom, fSetCom, fFuel, fSetLoc, fSetLocRot,
    fSetLinVel, fSetAngVel, fRent, fEnterSeat, fEnter, fStarter, fCompLoc;
static int oJake = -1;   // air7: MTEngineComponent NetLC_EngineHotState.JakeBrake (int8): held at 0, aircraft have no engine brake
static int oMoveOwner = -1, oPawnCtrl = -1, oPawnState = -1, oEngComp = -1, oRpm = -1, oSimRet = -1, pImp = -1, pImpVel = -1, pAng = -1, pAngVel = -1,
    pAngVelRet = -1, pRot = -1, pRelLoc = -1, pMassRet = -1, oRelLoc = -1, oCtlPawn = -1, hImp = -1;

enum Kind { HELI, PLANE };
struct Part { Ref c; int role = 0; double base[3] = {0, 0, 0}, baseRot[3] = {0, 0, 0}; bool based = false, rotBased = false; char side = 0;
    bool rest = false; int needle = -1; double radius = 0; int solid = -1; bool wet = false; double dryAt = 0, run = 1, ang = 0; int shown = -1; };   // role below
enum { R_MAIN = 1, R_TAIL, R_PROP, R_NOSEGEAR, R_MAINGEAR, R_DOOR, R_WHEEL, R_DASH, R_AIL, R_ELEV, R_RUD, R_FLAP, R_CAM, R_GAUGE,
       R_ALT100, R_ALT1000, R_VSI, R_ATT, R_HDG, R_THRLEVER, R_GLOW, R_BLUR, R_FLAPERON, R_NEEDLE, R_CABIN, R_LANDLAMP, R_YOKE, R_COLUMN, R_WHEELYOKE, R_PEDAL, R_LEVER, R_KNOB, R_STICK, R_COLL, R_GUARD, R_UNDER, R_TAXILAMP, R_INNER };
struct Craft {
    Ref v; Kind kind = HELI; const Profile* pf = nullptr /* planes */, *hp = &heliP /* helicopters */;
    std::vector<Part> parts;
    double spool = 0, rotorA = 0, tailA = 0, m0 = 0, calmSince = 0, lastLog = 0;
    double thr = 0, gearT = 1; bool gearDown = true, hasGear = false, comDone = false;
    bool landed = true, saidSim = false, floating = false, sinking = false, flooded = false, angles = false;
    double eng = 0, coll = 0, flap = 0, flapSet = 0 /* the lever: 0 up, 0.5 take-off, 1 landing */, defl[4] = {0, 0, 0, 0}, agl = 1e6, lastSpin = 0, nextMute = 0, nextShare = 0, nextDisc = 0, strikeAt = -100, autoro = 0, level = 0, sub = 0, live = 1, asym = 0, shown[3] = {0, 0, 0};   // defl: aileron, elevator, rudder, nose steer
    bool camDone = false, reversing = false, cabin = false /* the cabin light's switch */;
    double eff[2] = {0, 0};   // air18: aileron and elevator as the aircraft's inertia lets them act
    double wetT = 0, dryT = 0;   // s in the water / out of it since
    bool flew = false; double heldAt = 0; V lastVel, lastOm, lastAt;   // the last frame it flew, for the stop the game may still make
    V rc;   // helicopter: the commanded body rates, deg/s (roll right, pitch up, yaw right), lagged
    bool brakes = false, dragOff = false, dragSaid = false;
    bool slung = false;   // air10: something hangs on a winch
    bool left = false, manned = false; double share = 1, nextEng = 0, nextWash = 0, nextWake = 0; std::string engName;   // air15: heli_cabin.hpp
    double legD[3] = {0, 0, 0}, legWant[3] = {0, 0, 0}, nextLeg = 0, legLog = 0; bool legsDown = false;   // legsOnGround: nose, left, right; all three over ground
    std::vector<Ref> winches; double nextWinch = 0, strikeSaid = -100;
    std::vector<std::pair<Ref, int>> lights; bool lightsMade = false;   // (point light, 0 red 1 green 2 white 3 beacon)
    double tank = -1, burnt = 0, nextBurn = 0;   // litres: as we left it / used since
    std::vector<Ref> fills; float fillCd = 0; int lensOn = -1, lens = -1;   // the cabin's own light
};
static std::mutex lock;
static std::vector<std::pair<Ref, int>> found;   // (vehicle, kind) from the scan thread
static std::unordered_map<uintptr_t, std::vector<Part>> partsFound;
static std::unordered_map<uintptr_t, Craft> crafts;   // game thread only
static Ref localPC; static std::vector<Ref> pcsFound, players;   // air20: a listen host holds every player's controller; localPC is this machine's own
static std::vector<Ref> dashSockets;   // the instrument panel mesh's sockets (scan thread, under lock)
static volatile LONG queued;
static double now_s;

// what the HUD shows: the craft this machine's player flies (game thread)
struct Hud {
    bool on = false; Kind kind = HELI; std::string name;
    double ias = 0, gs = 0, altSea = 0, agl = 0, vs = 0, hdg = 0, pitch = 0, bank = 0, thr = 0, spool = 0, rpm = 0, fuel = -1,
           aoa = 0, slip = 0, gload = 1, mass = 0, gearT = 1, vsKmh = 0, px = 0, py = 0, coll = 0, eng = 0, flap = 0, rpmFull = 2800, rpmIdle = 700, mark[4] = {0, 0, 0, 0};   // mark, km/h: stall with flaps, stall, normal limit, never exceed
    bool stall = false, gearDown = true, hasGear = false, floating = false, landed = true, engine = false, sinking = false, flooded = false, reversing = false, strike = false, brakes = false, slung = false, hasDoor = false;
} hud;
static gpanel::Readings car;   // what the game's own hidden gauges say
static bool infoOn = true;   // air2: the key list shows on its own (the user could not find the controls); N hides it

static std::string lower(std::string s) { for (auto& c : s) c = (char)tolower((unsigned char)c); return s; }
static int kindOf(uintptr_t cls, const Profile** pf) {
    std::string n = lower(objName(cls));
    for (auto& p : profiles) for (auto& w : p.match) if (n.find(w) != std::string::npos) { if (pf) *pf = &p; return p.heli ? HELI : PLANE; }
    for (auto& w : words) if (n.find(w) != std::string::npos) return HELI;
    return -1;
}
static V vec(uintptr_t o, uintptr_t fn) { V r{}; if (fn) api->process_event(o, fn, &r); return r; }
static bool gameFocused() { DWORD pid = 0; GetWindowThreadProcessId(GetForegroundWindow(), &pid); return pid == GetCurrentProcessId(); }

// keys: the real keyboard, or the probe's held keys (HOLD <key> <seconds>)
static std::unordered_map<int, double> probeHeld;
static bool held(int vk) {
    auto it = probeHeld.find(vk);
    if (it != probeHeld.end() && it->second > now_s) return true;
    return gameFocused() && typing::down(vk);
}
static bool pressed(int vk) {   // edge: down now, up last frame
    static std::unordered_map<int, bool> was;
    bool d = held(vk), r = d && !was[vk];
    was[vk] = d;
    return r;
}

// the boats' rule: the movement owner's machine if that is a local player controller, else the authority
static bool simulatesHere(uintptr_t v) {
    uintptr_t pc = oMoveOwner >= 0 ? get<uintptr_t>(v + oMoveOwner) : 0;
    if (pc && !aliveObj(pc)) pc = 0;
    if (pc && cPlayerCtrl && !api->is_a(classOf(pc), cPlayerCtrl)) pc = 0;
    if (pc && fIsLocalCtrl) { bool local = false; api->process_event(pc, fIsLocalCtrl, &local); return local; }
    if (!fHasAuth) return true;
    bool auth = false; api->process_event(v, fHasAuth, &auth);
    return auth;
}
static bool drivenHere(uintptr_t v, bool& anyDriver) {
    uintptr_t c = oPawnCtrl >= 0 ? get<uintptr_t>(v + oPawnCtrl) : 0;
    anyDriver = c && aliveObj(c);
    if (!anyDriver && oPawnState >= 0) { const uintptr_t s = get<uintptr_t>(v + oPawnState); anyDriver = s && aliveObj(s); return false; }   // another player's controller never reaches this machine, his player state does
    if (!anyDriver || !cPlayerCtrl || !api->is_a(classOf(c), cPlayerCtrl) || !fIsLocalCtrl) return false;
    bool local = false; api->process_event(c, fIsLocalCtrl, &local);
    return local;
}
static double rpmOf(uintptr_t v) {
    uintptr_t e = oEngComp >= 0 ? get<uintptr_t>(v + oEngComp) : 0;
    return e && oRpm >= 0 ? get<float>(e + oRpm) : 0;
}
static int oIgn = -1;   // MTEngineComponent NetLC_EngineHotState.bIgnitionOn
static bool running(uintptr_t v) {
    uintptr_t e = oEngComp >= 0 ? get<uintptr_t>(v + oEngComp) : 0;
    return e && rpmOf(v) > kRunRpm && (oIgn < 0 || get<uint8_t>(e + oIgn) != 0);
}
static void relRot(const Ref& c, double pitch, double yaw, double roll) {
    if (!alive(c) || !fSetRelRot || pRot < 0) return;
    unsigned char q[0x200] = {0};
    double r[3] = {pitch, yaw, roll};
    memcpy(q + pRot, r, 24);
    api->process_event(c.o, fSetRelRot, q);
}
#include "flight_rest.hpp"
static void relLoc(const Ref& c, double x, double y, double z) {
    if (!alive(c) || !fSetRelLoc || pRelLoc < 0) return;
    unsigned char q[0x200] = {0};
    double r[3] = {x, y, z};
    memcpy(q + pRelLoc, r, 24);
    static const int pT = off(fSetRelLoc, "bTeleport");
    if (pT >= 0) q[pT] = 1;
    api->process_event(c.o, fSetRelLoc, q);
}
// ground below a point: the first blocking hit straight down (Visibility), or false over nothing within 2 km
static bool trace(uintptr_t ctx, V a, V b, V* at, const std::vector<uintptr_t>* skip = nullptr, uintptr_t* what = nullptr) {
    if (!fTrace || hImp < 0) return false;
    alignas(16) unsigned char t[0x400] = {0};
    static const int pCtx = off(fTrace, "WorldContextObject"), pA = off(fTrace, "Start"), pB = off(fTrace, "End"), pCh = off(fTrace, "TraceChannel"),
                     pCx = off(fTrace, "bTraceComplex"), pSelf = off(fTrace, "bIgnoreSelf"), pRet = off(fTrace, "ReturnValue"), pHit = off(fTrace, "OutHit");
    if (pCtx < 0 || pA < 0 || pB < 0 || pRet < 0 || pHit < 0 || pHit + hImp + 24 > (int)sizeof t) return false;
    memcpy(t + pCtx, &ctx, 8); memcpy(t + pA, &a, 24); memcpy(t + pB, &b, 24);
    if (pCh >= 0) t[pCh] = 0;
    if (pCx >= 0) t[pCx] = 0;
    if (pSelf >= 0) t[pSelf] = 1;   // our own body
    static const int pSkip = off(fTrace, "ActorsToIgnore"), hComp = [] { uintptr_t s = api->find_object("ScriptStruct", "HitResult", "/Script/Engine"); return s ? off(s, "Component") : -1; }();
    if (skip && !skip->empty() && pSkip >= 0) { const struct { const uintptr_t* d; int n, m; } l{skip->data(), (int)skip->size(), (int)skip->size()}; memcpy(t + pSkip, &l, 16); }
    api->process_event(sysCDO, fTrace, t);
    if (!t[pRet]) return false;
    memcpy(at, t + pHit + hImp, 24);
    if (what) { const int i = hComp >= 0 ? get<int>((uintptr_t)t + pHit + hComp, -1) : -1; const uintptr_t c = i > 0 ? api->object(i) : 0; *what = c ? outerOf(c) : 0; }   // the component's weak pointer -> its actor
    return true;
}
static bool rayHits(uintptr_t ctx, V a, V b) { V at; return trace(ctx, a, b, &at); }
// air27 (the user, near Jeju's airport: "it suddenly stopped in the air", and the gear key did nothing): the ray starts 2 m up, inside the hold, and met the freight lying there. A loaded aircraft
// thought it stood on the ground wherever it was. Cargo is never ground; nor is a vehicle or a person above our wheels (a car in the hold, somebody in the cabin).
static bool aboard(bool cargo, bool mover, double over) { return cargo || (mover && over > 30); }
static bool groundBelow(uintptr_t ctx, V at, double* z) {
    static uintptr_t cC = api->find_object("Class", "MTCargo", "/Script/MotorTown"), cP = api->find_object("Class", "Pawn", "/Script/Engine");
    V h; std::vector<uintptr_t> skip; uintptr_t a = 0;
    for (int i = 0; i < 24; i++) {
        if (!trace(ctx, at + V{0, 0, 200}, at + V{0, 0, -200000}, &h, &skip, &a)) return false;   // from above the gear (the origin is its ground contact)
        if (!a || !aliveObj(a) || !aboard(cC && api->is_a(classOf(a), cC), (cP && api->is_a(classOf(a), cP)) || (cVeh && api->is_a(classOf(a), cVeh)), h.z - at.z)) { *z = h.z; return true; }
        skip.push_back(a);
    }
    return false;   // 24 pieces on top of each other: nothing but freight
}

// ---- wind: one field for the map, slowly varying (deterministic in time, so two machines would agree given a clock) ----
static V windAt(V p, double t) {
    BtWeather bw;   // the Storm Weather plugin's wind when it is installed: storms, gusts, mountain turbulence, the same for everyone
    if (btWeather(p.x, p.y, p.z, bw)) return V{bw.wind[0], bw.wind[1], bw.wind[2]};
    const double a = (kWindFrom + 180) * D2R;   // blowing TOWARD; heading 0 = north = -Y in MT (UE: +X east, +Y south)
    V dir{sin(a), -cos(a), 0};
    double g = kGust * (0.6 * sin(t * 2 * 3.14159 / kGustPeriod) + 0.4 * sin(t * 2 * 3.14159 / (kGustPeriod * 0.37) + 1.3));
    double turbX = kTurb * (sin(t * 1.7 + p.x * 1e-4) + 0.5 * sin(t * 3.1 + p.y * 1.3e-4));
    double turbY = kTurb * (sin(t * 1.3 + p.y * 1e-4 + 2) + 0.5 * sin(t * 2.7 + p.x * 1.1e-4));
    double turbZ = 0.5 * kTurb * sin(t * 2.3 + (p.x + p.y) * 0.8e-4);
    V w = dir * (kWindSpeed + g) + V{turbX, turbY, turbZ};
    return w * 100;   // cm/s
}

// 27 Dec (storm3): what a storm's air does to the airframe beside the wind: roll, pitch, yaw in deg/s (right, up, right = +). No Storm Weather
// plugin, or calm air = zeros, and storm = false: everything then flies exactly as without it.
static V upsetAt(V p, bool& storm) { BtWeather bw; storm = btWeather(p.x, p.y, p.z, bw); return storm ? V{bw.upset[0], bw.upset[1], bw.upset[2]} : V{}; }
static double calmShare(V ups) { return 1 - smooth01(len(ups) / 8); }   // the self-levelling lets go as the air takes over (gone at 8 deg/s): it must not cancel a storm

// ---- the scan thread: aircraft, their moving parts, the local player controller ----
static int roleOf(const std::string& n, char& side) {
    side = n.empty() ? 0 : n.back();
    if (n.rfind("QX_AirDash", 0) == 0) return R_DASH;
    if (n == "CockpitCamera") return R_CAM;
    if (n.rfind("QX_CabinLight", 0) == 0) return R_CABIN;
    if (n.rfind("LandingLight", 0) == 0) return R_LANDLAMP;
    if (n.rfind("HeadLight_", 0) == 0) return R_TAXILAMP;
    if (n == "Interior") return R_INNER;
    if (n.rfind("Ctl", 0) == 0) { static const std::pair<const char*, int> c[] = {{"CtlYoke", R_YOKE}, {"CtlColumn", R_COLUMN}, {"CtlWheel", R_WHEELYOKE}, {"CtlPedal", R_PEDAL}, {"CtlLever", R_LEVER}, {"CtlKnob", R_KNOB}, {"CtlStick", R_STICK}, {"CtlColl", R_COLL}};
        for (auto& e : c) if (n.rfind(e.first, 0) == 0) return e.second; }
    if (n.rfind("Glow_", 0) == 0 && n.size() > 5) { side = n[5]; return R_GLOW; }   // Nav, Beacon, Strobe, Land: the lamps' lit state
    // air5 cockpit instruments (dc_work/aircraft/SEABIRD_NOTES.md section 8): our own needles and cards
    if (n == "Needle_Alt100") return R_ALT100;
    if (n == "Needle_Alt1000") return R_ALT1000;
    if (n == "Needle_Vsi") return R_VSI;
    if (n == "AttCard") return R_ATT;
    if (n == "HdgCard") return R_HDG;
    if (n == "ThrottleLever") return R_THRLEVER;
    if (n.rfind("Aileron", 0) == 0) return R_AIL;
    if (n.rfind("Elevator", 0) == 0) return R_ELEV;
    if (n.rfind("Rudder", 0) == 0) return R_RUD;
    if (n.rfind("Flaperon", 0) == 0) return R_FLAPERON;
    if (n.rfind("Blur", 0) == 0) return R_BLUR;   // BlurProp / BlurRotor: the disc drawn instead of turning blades
    if (n.rfind("Flap", 0) == 0) return R_FLAP;
    if (n == "MainRotor" || n == "MainRotorReverse") return R_MAIN;
    if (n == "TailRotor") return R_TAIL;
    if (n.rfind("Prop", 0) == 0) return R_PROP;
    if (n.find("GearDoor") != std::string::npos) return R_DOOR;
    if (n.rfind("NoseGear", 0) == 0) return R_NOSEGEAR;
    if (n.rfind("MainGear", 0) == 0) return R_MAINGEAR;
    if (n == "Undercarriage") return R_UNDER;          // the Skylark's fixed gear, one part
    if (n.rfind("LegGuard", 0) == 0) return R_GUARD;   // the hidden solid box round a gear leg (make_config.py leg_boxes)
    if (n.size() == 6 && n.rfind("Wheel", 0) == 0 && n[5] >= '0' && n[5] <= '9') return R_WHEEL;
    return 0;
}
static void scan() {
    std::vector<std::pair<Ref, int>> f; std::vector<const Profile*> fp; std::vector<Ref> veh, lake, deck, wid; flight::classes();
    std::vector<Ref> pcs, socks;
    static uintptr_t cSocket = api->find_object("Class", "StaticMeshSocket", "/Script/Engine");
    int n = api->num_objects();
    for (int i = 0; i < n; i++) {
        uintptr_t o = api->object(i);
        if (!o || isCDO(o) || (get<uint32_t>(o + L().obj_flags) & 0x40000000u)) continue;
        uintptr_t cls = classOf(o);
        if (cSocket && cls == cSocket && objName(outerOf(o)) == "SM_Air_Dash2") { socks.push_back({i, o}); continue; }
        if (cVeh && api->is_a(cls, cVeh)) { const Profile* q = nullptr; int k = kindOf(cls, &q); if (k >= 0) f.push_back({{i, o}, k}), fp.push_back(q); veh.push_back({i, o}); }
        else if (flight::sorted(i, o, cls, lake, deck, wid)) continue;
        else if (cPlayerCtrl && api->is_a(cls, cPlayerCtrl) && objName(cls).find("MotorTownPlayerController") != std::string::npos) pcs.push_back({i, o});
    }
    std::unordered_map<uintptr_t, std::vector<Part>> parts;
    if (!f.empty())
        for (int i = 0; i < n; i++) {   // a component's outer is its actor
            uintptr_t o = api->object(i);
            if (!o || isCDO(o)) continue;
            uintptr_t out = outerOf(o);
            bool mine = false, deep = false; const Profile* q = nullptr;
            for (size_t k = 0; k < f.size(); k++) if (f[k].first.o == out) { mine = true; q = fp[k]; break; }
            if (!mine && out) {   // air6: the game's MTDashboard makes its dash mesh component inside itself (outer = the Dashboard component)
                uintptr_t o2 = outerOf(out);
                for (auto& h : f) if (h.first.o == o2) { mine = deep = true; out = o2; break; }
            }
            if (!mine) continue;
            Part p; int r = deep ? 0 : flight::role(q, objName(o), p);
            static uintptr_t cSMC = api->find_object("Class", "StaticMeshComponent", "/Script/Engine");
            static int oSM = cSMC ? off(cSMC, "StaticMesh") : -1, oSock = cSMC ? off(cSMC, "AttachSocketName") : -1;
            if (!r && cSMC && oSock >= 0 && api->is_a(classOf(o), cSMC) && fname(o + oSock).rfind("Niddle_", 0) == 0) r = R_GAUGE;   // the game's own needles
            if (!r && cSMC && oSM >= 0 && api->is_a(classOf(o), cSMC)) {   // the v2 panel wherever it hangs: found by its mesh
                uintptr_t sm = get<uintptr_t>(o + oSM);
                if (sm && objName(sm) == "SM_Air_Dash2") r = R_DASH;
            }
            if (deep && r != R_DASH && r != R_GAUGE) continue;
            if (!r) continue;
            p.c = {i, o}; p.role = r; if (q && q->data) flight::restOf(p);
            parts[out].push_back(p);
        }
    std::lock_guard<std::mutex> g(lock);
    if (f.size() != found.size()) MT_LOG("aircraft in the world: %zu", f.size());
    found.swap(f);
    partsFound.swap(parts);
    dashSockets.swap(socks); flight::vehicles.swap(veh); flight::lakes.swap(lake); flight::decks.swap(deck); flight::screens.swap(wid);
    pcsFound.swap(pcs);
}
template <class A, class L_> static Ref ownOf(const std::vector<Ref>& all, A live, L_ local) { for (auto& r : all) if (live(r) && local(r)) return r; return {}; }   // never "the first one": on a host that was the guest's (28 Dec)
static void pickPlayers() {
    { std::lock_guard<std::mutex> g(lock); players = pcsFound; }
    localPC = ownOf(players, [](const Ref& r) { return alive(r); }, [](const Ref& r) { bool l = false; if (fIsLocalCtrl) api->process_event(r.o, fIsLocalCtrl, &l); return l; });
}

// ---- the probe (plugins\air_probe.cmd), game thread ----
struct FStr { const wchar_t* d; int n, m; };
static uintptr_t playerPC() { return alive(localPC) ? localPC.o : 0; }
static uintptr_t playerPawn() { uintptr_t c = playerPC(); return c && oCtlPawn >= 0 ? get<uintptr_t>(c + oCtlPawn) : 0; }
static void setActorLoc(uintptr_t a, V at) {
    if (!fSetLoc) return;
    alignas(16) unsigned char q[0x200] = {0};
    memcpy(q + off(fSetLoc, "NewLocation"), &at, 24);
    q[off(fSetLoc, "bTeleport")] = 1;
    api->process_event(a, fSetLoc, q);
}
static void stopBody(uintptr_t v) {
    uintptr_t root = 0; api->process_event(v, fRoot, &root);
    if (!aliveObj(root)) return;
    if (fSetLinVel) { alignas(16) unsigned char q[0x40] = {0}; api->process_event(root, fSetLinVel, q); }
    if (fSetAngVel) { alignas(16) unsigned char q[0x40] = {0}; api->process_event(root, fSetAngVel, q); }
}
static void vehTp(uintptr_t v, V at, double yaw) {
    if (!fSetLocRot) return;
    alignas(16) unsigned char q[0x200] = {0};
    double r[3] = {0, yaw, 0};
    memcpy(q + off(fSetLocRot, "NewLocation"), &at, 24); memcpy(q + off(fSetLocRot, "NewRotation"), r, 24);
    q[off(fSetLocRot, "bTeleport")] = 1;
    api->process_event(v, fSetLocRot, q);
    stopBody(v);
}
static std::vector<uintptr_t> actorsOf(uintptr_t cls, uintptr_t ctx);   // heli_cargo.hpp
static uintptr_t nearestCraft(const std::string& word, double* dist) {
    uintptr_t p = playerPawn(), best = 0; double bd = 1e18;
    V me = p ? vec(p, fLoc) : V{};
    for (auto& kv : crafts) {
        if (!alive(kv.second.v)) continue;
        if (!word.empty() && lower(objName(classOf(kv.first))).find(lower(word)) == std::string::npos) continue;
        double d = len(vec(kv.first, fLoc) - me);
        if (d < bd) { bd = d; best = kv.first; }
    }
    if (dist) *dist = bd;
    return best;
}
static double starterUntil = 0; static Ref starterVeh;
#if !defined(FLIGHT_FRAMEWORK) || defined(FLIGHT_PROBE)
static bool probeMore(const std::string& c, const char* line); static void pilotTick();   // heli_probe.hpp
static void probeTick() {
    static std::wstring path = gameDir() + L"plugins\\air_probe.cmd";
    static double nextCheck = 0;
    pilotTick();
    if (starterVeh.o && now_s > starterUntil) {   // release the starter
        if (alive(starterVeh) && fStarter) {
            uintptr_t e = get<uintptr_t>(starterVeh.o + oEngComp);
            if (aliveObj(e)) { unsigned char q[0x10] = {0}; api->process_event(e, fStarter, q); }
        }
        starterVeh = {};
        MT_LOG("PROBE starter released");
    }
    if (now_s < nextCheck) return;
    nextCheck = now_s + 0.25;
    FILE* fh = _wfopen(path.c_str(), L"r");
    if (!fh) return;
    char line[256] = {0};
    if (!fgets(line, sizeof line, fh)) line[0] = 0;
    fclose(fh);
    DeleteFileW(path.c_str());
    char cmd[32] = {0}, a1[64] = {0}; double x = 0, y = 0, z = 0, w = 0;
    int nf = sscanf(line, "%31s %63s", cmd, a1);
    if (nf < 1) return;
    std::string c = cmd;
    uintptr_t me = playerPawn();
    V meAt = me ? vec(me, fLoc) : V{};
    MT_LOG("PROBE cmd %s", line);
    if (probeMore(c, line)) return;
    if (c == "WHERE") {
        MT_LOG("PROBE WHERE pawn %s at %.0f %.0f %.0f", me ? objName(classOf(me)).c_str() : "none", meAt.x, meAt.y, meAt.z);
        for (auto& kv : crafts) {
            if (!alive(kv.second.v)) continue;
            V at = vec(kv.first, fLoc);
            MT_LOG("PROBE CRAFT %s at %.0f %.0f %.0f, %.0f m away%s", objName(classOf(kv.first)).c_str(), at.x, at.y, at.z, len(at - meAt) / 100,
                   kv.first == me ? " (driven by us)" : "");
        }
    } else if (c == "TP" && sscanf(line, "%*s %lf %lf %lf", &x, &y, &z) == 3) {
        if (me) setActorLoc(me, {x, y, z});
    } else if (c == "VTP" && sscanf(line, "%*s %lf %lf %lf %lf", &x, &y, &z, &w) >= 3) {
        uintptr_t v = me && api->is_a(classOf(me), cVeh) ? me : nearestCraft("", nullptr);
        if (v) { vehTp(v, {x, y, z}, w); MT_LOG("PROBE VTP %s -> %.0f %.0f %.0f yaw %.0f", objName(classOf(v)).c_str(), x, y, z, w); }
    } else if (c == "ENTER" || c == "SEAT" || c == "RENT") {
        double d = 0; uintptr_t v = 0, pc = playerPC();
        if (nf > 1 && !strcmp(a1, "car")) {   // the nearest road vehicle, somebody's or not
            d = 1e18;
            if (me) for (uintptr_t o : actorsOf(cVeh, me)) {
                const std::string n = objName(classOf(o)); if (crafts.count(o)) continue;
                bool other = false; for (const char* w : {"Boat", "Sub_", "Ship", "Trailer", "Cage", "Cotra", "Bike"}) other |= n.find(w) != std::string::npos;
                const double k = len(vec(o, fLoc) - vec(me, fLoc)); if (!other && k < d) { d = k; v = o; }
            }
        } else v = nearestCraft(nf > 1 ? a1 : "", &d);
        if (!v || !pc) { MT_LOG("PROBE ENTER: no %s", v ? "player controller" : "aircraft"); return; }
        if (c == "ENTER" && me && !api->is_a(classOf(me), cVeh)) setActorLoc(me, vec(v, fLoc) + V{0, 0, 150});
        if (c != "RENT" && fEnter) {
            alignas(16) unsigned char q[0x40] = {0};
            memcpy(q + off(fEnter, "Vehicle"), &v, 8); q[off(fEnter, "SeatType")] = 1;
            if (off(fEnter, "bSteal") >= 0) q[off(fEnter, "bSteal")] = 1;
            api->process_event(pc, fEnter, q);
        }
        if (c != "SEAT" && fRent) {   // a dealer vehicle seats its renter through ServerRent (the swallow probes, S6/S9/S10b)
            alignas(16) unsigned char q[0x40] = {0};
            memcpy(q + off(fRent, "Vehicle"), &v, 8);
            api->process_event(pc, fRent, q);
        }
        if (fEnterSeat) {
            static const wchar_t* nm = L"DriverSeat";
            FStr fs{nm, 11, 11};
            alignas(16) unsigned char q[0x80] = {0};
            memcpy(q + off(fEnterSeat, "Vehicle"), &v, 8); memcpy(q + off(fEnterSeat, "SeatName"), &fs, sizeof fs);
            api->process_event(pc, fEnterSeat, q);
        }
        MT_LOG("PROBE %s %s (%.0f m)", c.c_str(), objName(classOf(v)).c_str(), d / 100);
    } else if (c == "WHEELS") {   // where the physics wheels are (relative to the body, and the ground under each)
        uintptr_t v = me && api->is_a(classOf(me), cVeh) ? me : nearestCraft("", nullptr);
        auto it = crafts.find(v);
        static uintptr_t fCL = api->find_object("Function", "K2_GetComponentLocation", "SceneComponent");
        if (it != crafts.end())
            for (auto& p : it->second.parts) if (p.role == R_WHEEL && alive(p.c) && oRelLoc >= 0 && fCL) {
                double rl[3]; memcpy(rl, (void*)(p.c.o + oRelLoc), 24);
                V w = vec(p.c.o, fCL); double gz = 0; bool g = groundBelow(v, w + V{0, 0, 300}, &gz);
                MT_LOG("PROBE WHEEL %s rel %.0f %.0f %.0f world z %.0f, ground %s %.0f (centre %.0f cm over it)", objName(p.c.o).c_str(), rl[0], rl[1], rl[2], w.z,
                       g ? "at" : "NOT FOUND", gz, w.z - gz);
            }
    } else if (c == "BUS") {   // does the game give this aircraft its bus component (passenger jobs)? and how many seats
        uintptr_t v = me && api->is_a(classOf(me), cVeh) ? me : nearestCraft(nf > 1 ? a1 : "", nullptr);
        static int oBus = cVeh ? off(cVeh, "Net_BusComponent") : -1, oSeats = cVeh ? off(cVeh, "Seats") : -1;
        uintptr_t b = v && oBus >= 0 ? get<uintptr_t>(v + oBus) : 0;
        static uintptr_t cBC = api->find_object("Class", "MTVehicleBusComponent", "/Script/MotorTown");
        static int oRK = cBC ? off(cBC, "Net_RouteKey") : -1;
        MT_LOG("PROBE BUS %s: bus component %s, %d seats, route %s", v ? objName(classOf(v)).c_str() : "none", b ? objName(classOf(b)).c_str() : "NONE",
               v && oSeats >= 0 ? get<int>(v + oSeats + 8) : -1, b && oRK >= 0 ? fname(b + oRK).c_str() : "-");
    } else if (c == "ROUTE") {   // ServerSetBusRoute(this aircraft, key): does the game take a bus route on it
        static uintptr_t fSR = api->find_object("Function", "ServerSetBusRoute", "MotorTownPlayerController");
        uintptr_t v = me && api->is_a(classOf(me), cVeh) ? me : 0, pc = playerPC();
        if (fSR && v && pc && nf > 1) {
            unsigned char q[0x40] = {0}; uint32_t fnm[2] = {(uint32_t)api->name_index(a1), 0};
            memcpy(q + off(fSR, "Vehicle"), &v, 8); memcpy(q + off(fSR, "RouteKey"), fnm, 8);
            api->process_event(pc, fSR, q);
            MT_LOG("PROBE ROUTE asked %s on %s", a1, objName(classOf(v)).c_str());
        }
    } else if (c == "TIME") {   // the clock (bus_probe's setHour): daylight for screenshots
        static uintptr_t fCS = api->find_object("Function", "ClientSetTimeOfDay", "MotorTownPlayerController");
        uintptr_t pc = playerPC(), sky = 0, cfg = 0;
        for (int i = 0, n = api->num_objects(); i < n && (!sky || !cfg); i++) {
            uintptr_t o = api->object(i);
            if (!o || isCDO(o)) continue;
            std::string cn = objName(classOf(o));
            if (!sky && cn.find("MTSunSky") != std::string::npos) sky = o;
            if (!cfg && cn.find("MTTimeOfDayConfig") != std::string::npos) cfg = o;
        }
        uintptr_t sP = api->find_object("ScriptStruct", "MTTimeOfDayConfigParams", "/Script/MotorTown");
        int oT = cfg ? off(classOf(cfg), "TimeOfDayConfig") : -1;
        float speed = oT >= 0 && sP ? get<float>(cfg + oT + off(sP, "Speed")) : 1;
        int day = sky && off(classOf(sky), "Day") >= 0 ? get<int>(sky + off(classOf(sky), "Day")) : 0;
        struct { float tod, speed; int day; } q = {(float)atof(a1), speed, day};
        if (fCS && pc) { api->process_event(pc, fCS, &q); MT_LOG("PROBE TIME %.1f (speed %.2f, day %d)", q.tod, speed, day); }
    } else if (c == "EXIT") {
        static uintptr_t fExit = api->find_object("Function", "ServerExitVehicle", "MotorTownPlayerController");
        uintptr_t pc = playerPC();
        if (fExit && pc) { unsigned char q[0x10] = {0}; api->process_event(pc, fExit, q); }
    } else if (c == "ENGINE") {
        uintptr_t v = me && api->is_a(classOf(me), cVeh) ? me : nearestCraft("", nullptr);
        uintptr_t e = v && oEngComp >= 0 ? get<uintptr_t>(v + oEngComp) : 0;
        if (aliveObj(e) && fStarter) {
            unsigned char q[0x10] = {0}; q[off(fStarter, "bOn")] = 1;
            api->process_event(e, fStarter, q);
            starterVeh = refOf(v); starterUntil = now_s + (nf > 1 ? atof(a1) : 3.0);
            MT_LOG("PROBE starter on (%s, rpm %.0f)", objName(classOf(v)).c_str(), rpmOf(v));
        } else MT_LOG("PROBE ENGINE: no engine component");
    } else if (c == "THR") {
        for (auto& kv : crafts) if (kv.first == me) (kv.second.kind == HELI ? kv.second.coll : kv.second.thr) = clampd(atof(a1), 0, 1);
    } else if (c == "HOLD") {
        double s = 1; sscanf(line, "%*s %*s %lf", &s);
        std::string k = a1; int vk = 0;
        if (k == "SPACE") vk = VK_SPACE; else if (k == "CTRL") vk = VK_CONTROL; else if (k == "SHIFT") vk = VK_SHIFT;
        else if (k.size() == 1) vk = (unsigned char)toupper(k[0]);
        if (vk) probeHeld[vk] = now_s + s;
    } else if (c == "GEAR") {
        for (auto& kv : crafts) if (kv.first == me && kv.second.hasGear) { kv.second.gearDown = !kv.second.gearDown; MT_LOG("PROBE gear %s", kv.second.gearDown ? "DOWN" : "UP"); }
    } else if (c == "INFO") {
        infoOn = !infoOn;
    } else if (c == "STATE") {
        MT_LOG("PROBE STATE on %d %s ias %.0f km/h gs %.0f alt %.1f m agl %.1f m vs %.1f m/s hdg %.0f pitch %.1f bank %.1f thr %.2f spool %.2f rpm %.0f fuel %.2f aoa %.1f stall %d gear %.2f landed %d float %d mass %.0f",
               hud.on, hud.name.c_str(), hud.ias, hud.gs, hud.altSea, hud.agl, hud.vs, hud.hdg, hud.pitch, hud.bank, hud.thr, hud.spool, hud.rpm, hud.fuel,
               hud.aoa, hud.stall, hud.gearT, hud.landed, hud.floating, hud.mass);
    }
}

#endif
// ---- parts: rotors, propellers, gear legs, gear doors, the physics wheels (on every machine that draws them) ----
// air2: the spinning parts turn on WALL time and are also turned from the HUD draw (every rendered frame): the tick runs on
// a queue that can miss a frame, and at 1140 deg/s a missed frame showed as the rotor sticking for a moment (the user).
static void spin(Craft& h) {
    useHeli(h);
    if (h.lastSpin <= 0) { h.lastSpin = now_s; return; }
    const double dt = clampd(now_s - h.lastSpin, 0, 0.1);
    h.lastSpin = now_s;
    if (dt <= 0) return;
    const double rotor = h.kind == HELI ? h.spool : 0, prop = h.kind == PLANE ? h.eng : 0;
    h.rotorA = fmod(h.rotorA + rotor * kMainRpm * 6.0 * dt, 360.0);
    h.tailA = fmod(h.tailA + rotor * kTailRpm * 6.0 * dt, 360.0);
    for (auto& p : h.parts) {
        if (p.role == R_MAIN) turn(p, 0, p.side == 'e' ? -h.rotorA : h.rotorA, 0);
        else if (p.role == R_BLUR) p.side == 'r' ? turn(p, 0, h.rotorA * 0.1, 0) : turn(p, 0, 0, h.rotorA * 0.1);
        else if (p.role == R_TAIL) turn(p, h.tailA, 0, 0);
        else if (p.role == R_PROP) { p.ang = fmod(p.ang + prop * p.run * (h.pf ? h.pf->propRpm : 0) * 6.0 * dt, 360.0); turn(p, 0, 0, p.ang); }
    }
}
static void spinAll() { now_s = [] { static LARGE_INTEGER hz; if (!hz.QuadPart) QueryPerformanceFrequency(&hz); LARGE_INTEGER t; QueryPerformanceCounter(&t); return (double)t.QuadPart / hz.QuadPart; }();
    for (auto& kv : crafts) if (alive(kv.second.v)) spin(kv.second); }
// the gearbox in neutral, always (the user: aircraft have no gears; first gear flopped the plane backwards and spun the
// helicopter's wheels). FMHTransmissionGear: ratio, inertia, FString = 24 B; neutral = the gear with ratio 0.
static void holdNeutral(uintptr_t v) {
    static uintptr_t cTr = api->find_object("Class", "MHTransmissionComponent", "/Script/MotorTown"),
                     sProp = api->find_object("ScriptStruct", "MHTransmissionProperty", "/Script/MotorTown");
    static int oTr = cVeh ? off(cVeh, "TransmissionComponent") : -1, oProp = cTr ? off(cTr, "TransmissionProperty") : -1,
               oCur = cTr ? off(cTr, "CurrentGear") : -1, oGears = sProp ? off(sProp, "Gears") : -1;
    uintptr_t tr = oTr >= 0 ? get<uintptr_t>(v + oTr) : 0;
    if (!tr || oProp < 0 || oCur < 0 || oGears < 0) return;
    uintptr_t g = get<uintptr_t>(tr + oProp + oGears); int n = get<int>(tr + oProp + oGears + 8), neutral = -1;
    for (int i = 0; i < n && i < 32; i++) if (get<float>(g + 24ull * i) == 0.0f) { neutral = i; break; }
    if (neutral >= 0 && get<int>(tr + oCur) != neutral) wr(tr + oCur, &neutral, 4);
    static bool said = false;
    if (!said && neutral >= 0) { said = true; MT_LOG("aircraft: gearbox held in neutral (gear %d of %d)", neutral, n); }
}
// ---- air9: the game's pedals ----
// Every vehicle tick copies MTVehicle Throttle / Brake / HandBrake into its physics state (exe+0x61cc49e on 0.7.21). The
// input step before it re-applies the handbrake latch the game releases only on its own throttle key, which we swallow: that
// held the planes (26 Dec log: 0.44 g of thrust, no movement). So the copy itself is ours: for our aircraft it takes these
// values, everything else in the game keeps its own.
struct Pedal { volatile uintptr_t veh; volatile float t, b, h; volatile ULONGLONG at; };
static Pedal pedals[32]; static int stT, stB, stH; static bool pedalsOn = false;
static void pedalFix(uintptr_t veh) {   // called from the vehicle tick (any thread it runs on): no engine calls
    for (auto& p : pedals)
        if (p.veh == veh && GetTickCount64() - p.at < 500) { *(float*)(veh + stT) = p.t; *(float*)(veh + stB) = p.b; *(float*)(veh + stH) = p.h; return; }
}
static void setPedals(uintptr_t v, double thr, double brake, double hand) {
    Pedal* use = nullptr;
    for (auto& p : pedals) if (p.veh == v) { use = &p; break; }
    if (!use) for (auto& p : pedals) if (!p.veh || GetTickCount64() - p.at > 2000) { use = &p; break; }
    if (use) { use->t = (float)clampd(thr, 0, 1); use->b = (float)clampd(brake, 0, 1); use->h = (float)clampd(hand, 0, 1); use->at = GetTickCount64(); use->veh = v; }
    if (!pedalsOn && cVeh) {   // the copy was not found: the old way, the vehicle's own fields (the latch may win)
        static int oT = off(cVeh, "Throttle"), oB = off(cVeh, "Brake"), oH = off(cVeh, "HandBrake");
        float t = (float)thr, b = (float)brake, z = (float)hand;
        if (oT >= 0) wr(v + oT, &t, 4);
        if (oB >= 0 && b > 0) wr(v + oB, &b, 4);
        if (oH >= 0) wr(v + oH, &z, 4);
    }
}
// air10: the engine never got that value (26 Dec log: 663 rpm at full lever, all session). It is fed elsewhere: the vehicle's
// engine step passes MTVehicle.Throttle to MTEngineComponent::SetThrottle (exe+0x61c4906 on 0.7.21). Ours goes in right there.
static int fieldThr = -1;
static void throttleFix(uintptr_t veh) {
    for (auto& p : pedals) if (p.veh == veh && GetTickCount64() - p.at < 500) { *(float*)(veh + fieldThr) = p.t; return; }
}
static unsigned char* throttleStub(uintptr_t site, uintptr_t setThrottle, int oEng) {   // replaces lea rbx,[rdi+Throttle]; movss xmm1,[rbx]; call SetThrottle (16 bytes)
    unsigned char* s = (unsigned char*)VirtualAlloc(nullptr, 256, MEM_COMMIT | MEM_RESERVE, PAGE_EXECUTE_READWRITE);
    if (!s) return nullptr;
    unsigned char* q = s;
    auto put = [&](std::initializer_list<int> b) { for (int x : b) *q++ = (unsigned char)x; };
    auto put64 = [&](uint64_t v) { memcpy(q, &v, 8); q += 8; };
    put({0x48, 0x89, 0xF9, 0x48, 0xB8}); put64((uint64_t)&throttleFix); put({0xFF, 0xD0});       // mov rcx, rdi; call throttleFix (a call stood here: only rcx was live)
    put({0x48, 0x8B, 0x8F}); memcpy(q, &oEng, 4); q += 4;                                          // mov rcx, [rdi+engine]
    memcpy(q, (void*)site, 11); q += 11;                                                           // the original lea and movss
    put({0x48, 0xB8}); put64(setThrottle); put({0xFF, 0xD0});                                      // call SetThrottle
    put({0xFF, 0x25, 0, 0, 0, 0}); put64(site + 16);                                               // jmp back
    FlushInstructionCache(GetCurrentProcess(), s, (SIZE_T)(q - s));
    return s;
}
static bool hookThrottle() {
    fieldThr = off(cVeh, "Throttle");
    uintptr_t at = 0; int oEng = 0;
    for (uintptr_t m : find_sig("48 8B 8F ?? ?? 00 00 48 8D 9F ?? ?? 00 00 F3 0F 10 0B E8")) {
        int e, t; memcpy(&e, (void*)(m + 3), 4); memcpy(&t, (void*)(m + 10), 4);
        if (t == fieldThr && e == oEngComp) { if (at) return false; at = m + 7; oEng = e; }
    }
    if (!at) return false;
    int rel; memcpy(&rel, (void*)(at + 12), 4);
    unsigned char* s = throttleStub(at, at + 16 + rel, oEng);
    if (!s) return false;
    unsigned char p[16] = {0x48, 0xB8}; uintptr_t to = (uintptr_t)s; memcpy(p + 2, &to, 8); p[10] = 0xFF; p[11] = 0xE0; p[12] = p[13] = p[14] = p[15] = 0x90;
    return api->patch_bytes(at, p, sizeof p) != 0;
}
// air10: "flying means jump that never stops": the game's own vehicle-jump counter ("Jump: 1234.5m" on the HUD, "Jump Distance"
// after landing) runs whenever no wheel touches the ground. Its state sits in the vehicle: {float cooldown; FVector start; bool
// inAir}; a zero start means no jump, so ours is kept at zero. Found through the vehicle tick's call (exe+0x61c8d7b on 0.7.21).
static int oJump = -1;
static void findJump() {
    auto f = find_sig("48 89 5C 24 10 57 48 83 EC 50 48 8B 05 ?? ?? ?? ?? 48 8B FA 48 8B D9 83 38 00 74 2A F7 82 ?? ?? 00 00 00 80 00 00 74 1E 33 C0 89 01 48 89 41 08 48 89 41 10 48 89 41 18 88 41 20");
    if (f.size() == 1) for (uintptr_t m : find_sig("48 8D 8F ?? ?? 00 00 0F 28 D6 48 8B D7 E8")) {
        int rel, o; memcpy(&rel, (void*)(m + 14), 4); memcpy(&o, (void*)(m + 3), 4);
        if (m + 18 + rel == f[0]) oJump = o;
    }
    MT_LOG("aircraft: the game's jump counter %s", oJump > 0 ? "is off for aircraft" : "NOT found -- it will count while flying");
}
static void noJump(uintptr_t v) {
    if (oJump <= 0) return;
    static const unsigned char zero[25] = {0};   // start (3 doubles) and inAir
    if (memcmp((void*)(v + oJump + 8), zero, sizeof zero)) wr(v + oJump + 8, zero, sizeof zero);
}
static int oLatch = -1;   // DrivingInput's handbrake latch: cleared for a seated pilot so the dash light goes out too
static unsigned char* pedalStub(uintptr_t site, uintptr_t cont) {   // site: the 12-byte handbrake copy it replaces
    unsigned char* s = (unsigned char*)VirtualAlloc(nullptr, 256, MEM_COMMIT | MEM_RESERVE, PAGE_EXECUTE_READWRITE);
    if (!s) return nullptr;
    unsigned char* q = s;
    auto put = [&](std::initializer_list<int> bytes) { for (int x : bytes) *q++ = (unsigned char)x; };
    auto put64 = [&](uint64_t v) { memcpy(q, &v, 8); q += 8; };
    memcpy(q, (void*)site, 12); q += 12;                                 // the original handbrake copy
    put({0x9C, 0x51, 0x52, 0x41, 0x50, 0x41, 0x51, 0x41, 0x52, 0x41, 0x53});   // pushfq (the jne after the site reads ZF); push rcx, rdx, r8..r11
    put({0x49, 0x89, 0xE3, 0x48, 0x83, 0xE4, 0xF0});                     // mov r11, rsp; and rsp, -16
    put({0x48, 0x81, 0xEC, 0x90, 0x00, 0x00, 0x00});                     // sub rsp, 90h
    put({0x4C, 0x89, 0x9C, 0x24, 0x80, 0x00, 0x00, 0x00});               // mov [rsp+80h], r11
    for (int r = 0; r < 6; r++) put({0xF3, 0x0F, 0x7F, 0x44 | (r << 3), 0x24, 0x20 + 16 * r});   // movdqu [rsp+20h+16r], xmm r
    put({0x48, 0x89, 0xD9, 0x48, 0xB8}); put64((uint64_t)&pedalFix);     // mov rcx, rbx (the vehicle); mov rax, pedalFix
    put({0xFF, 0xD0});                                                   // call rax
    for (int r = 0; r < 6; r++) put({0xF3, 0x0F, 0x6F, 0x44 | (r << 3), 0x24, 0x20 + 16 * r});
    put({0x4C, 0x8B, 0x9C, 0x24, 0x80, 0x00, 0x00, 0x00, 0x4C, 0x89, 0xDC});   // mov r11, [rsp+80h]; mov rsp, r11
    put({0x41, 0x5B, 0x41, 0x5A, 0x41, 0x59, 0x41, 0x58, 0x5A, 0x59, 0x9D});   // pop r11..r8, rdx, rcx; popfq
    put({0xFF, 0x25, 0, 0, 0, 0}); put64(cont);                          // jmp cont
    FlushInstructionCache(GetCurrentProcess(), s, (SIZE_T)(q - s));
    return s;
}
static void hookPedals() {
    if (!kGameThrottle) return;
    const int oT = off(cVeh, "Throttle"), oB = off(cVeh, "Brake"), oH = off(cVeh, "HandBrake");
    uintptr_t at = 0;
    for (uintptr_t m : find_sig("8B 83 ?? ?? 00 00 89 83 ?? ?? 00 00 8B 83 ?? ?? 00 00 89 83 ?? ?? 00 00 8B 83 ?? ?? 00 00 89 83 ?? ?? 00 00")) {
        int a[6]; for (int k = 0; k < 6; k++) memcpy(&a[k], (void*)(m + 6 * k + 2), 4);
        if (a[0] == oT && a[2] == oB && a[4] == oH && a[3] == a[1] + 4 && a[5] == a[1] + 8) { if (at) { at = 0; break; } at = m; stT = a[1]; stB = a[3]; stH = a[5]; }
    }
    auto l = find_sig("44 39 A9 ?? ?? 00 00 7C 06 41 0F 28 C2 EB 05 F3 0F 10 41");
    if (l.size() == 1) memcpy(&oLatch, (void*)(l[0] + 3), 4);
    if (!at) { MT_LOG("aircraft pedals: the game's code moved -- the handbrake may hold the planes"); return; }
    const uintptr_t site = at + 24;
    unsigned char* s = pedalStub(site, at + 36);
    if (!s) return;
    unsigned char p[12] = {0x48, 0xB8}; uintptr_t to = (uintptr_t)s; memcpy(p + 2, &to, 8); p[10] = 0xFF; p[11] = 0xE0;   // mov rax, stub; jmp rax (rax is dead, flags kept)
    pedalsOn = api->patch_bytes(site, p, sizeof p) != 0;
    MT_LOG("aircraft pedals: %s (exe+0x%llx), handbrake latch %s", pedalsOn ? "ours" : "PATCH FAILED", (unsigned long long)(site - api->module_base()), oLatch > 0 ? "found" : "NOT found");
    MT_LOG("aircraft engine throttle: %s", hookThrottle() ? "the lever's" : "NOT found -- the rpm will not follow the lever");
}
static void clearLatch(uintptr_t v) {
    static int oIn = cVeh ? off(cVeh, "DrivingInput") : -1;
    if (oLatch <= 0 || oIn < 0) return;
    uintptr_t in = get<uintptr_t>(v + oIn);
    int now = aliveObj(in) ? get<int>(in + oLatch) : 0, zero = 0;
    if (now >= 1 && now <= 3) wr(in + oLatch, &zero, 4);
}
// air9: planes only: the game's own air drag takes the whole bounding box, wings included, as a brick's face (it stopped the
// Skylark at 105..116 km/h at full throttle and cost 27 km/h in 4 s after shutdown). The coefficient the physics copies
// every tick (the second float of AirDragCoeff) goes to 0; the drag in planeCore is then the only one.
static void dropGameDrag(Craft& h) {
    static const int oD = off(cVeh, "AirDragCoeff"), oL = off(cVeh, "AeroLiftCoeff");
    if (oD < 0 || oL != oD + 0x10) return;
    const float now = get<float>(h.v.o + oD + 4, -1.f), zero = 0;
    if (!(now >= 0 && now <= 10)) { h.dragOff = false; return; }
    if (now > 0) wr(h.v.o + oD + 4, &zero, 4);
    h.dragOff = true;
    if (!h.dragSaid) { h.dragSaid = true; MT_LOG("aircraft %s: the game's air drag coefficient %.2f -> 0", objName(classOf(h.v.o)).c_str(), now); }
}
// the camera this machine renders from (the player controller's camera manager); right = its right-hand direction
static bool cameraAt(V* at, V* right) {
    static uintptr_t fCam = api->find_object("Function", "GetCameraLocation", "PlayerCameraManager"), fCamR = api->find_object("Function", "GetCameraRotation", "PlayerCameraManager");
    static int oPCM = cPlayerCtrl ? off(cPlayerCtrl, "PlayerCameraManager") : -1;
    uintptr_t pc = alive(localPC) ? localPC.o : 0, cm = pc && oPCM >= 0 ? get<uintptr_t>(pc + oPCM) : 0;
    if (!fCam || !fCamR || !aliveObj(cm)) return false;
    *at = vec(cm, fCam);
    const double yaw = vec(cm, fCamR).y * D2R;   // FRotator: pitch, yaw, roll
    *right = V{-sin(yaw), cos(yaw), 0};
    return finite3(*at) && finite3(*right);
}
#include "heli_sound.hpp"
#include "flight_hold.hpp"
// the one value the thrust, the engine's rpm, the gauge and the sound all follow: the lever after the engine's short spool
static double fullRpm(uintptr_t v); static double fullRpm(const Craft& h); static double idleRpm(const Craft& h);
static double powerOf(const Craft& h) { return h.kind == PLANE && h.pf ? clampd((h.eng - h.pf->idle) / (1 - h.pf->idle), 0, 1) : h.coll; }
// the base truck's own engine loops, silent while ours plays
static void muteTruck(Craft& h) {
    if (now_s < h.nextMute || !snd::open_) return;
    h.nextMute = now_s + 0.25;
    static uintptr_t cEng = api->find_object("Class", "MTEngineComponent", "/Script/MotorTown"), fVol = api->find_object("Function", "SetVolumeMultiplier", "AudioComponent");
    static const int o[3] = {cEng ? off(cEng, "AudioComponent") : -1, cEng ? off(cEng, "IntakeAudioComponent") : -1, cEng ? off(cEng, "JakeBrakeAudioComponent") : -1};
    uintptr_t e = oEngComp >= 0 ? get<uintptr_t>(h.v.o + oEngComp) : 0;
    if (!aliveObj(e) || !fVol) return;
    static uintptr_t cAu = api->find_object("Class", "AudioComponent", "/Script/Engine"), fPause = api->find_object("Function", "SetPaused", "AudioComponent"),
                     cES = api->find_object("Class", "MTEngineSoundComponent", "/Script/MotorTown");
    static const int oES = cEng ? off(cEng, "EngineSoundComponent") : -1, oArr[2] = {cES ? off(cES, "EngineAudioComponents") : -1, cES ? off(cES, "ExhaustAudioComponents") : -1};
    auto mute = [&](uintptr_t a) {
        if (!aliveObj(a) || !cAu || !api->is_a(classOf(a), cAu)) return;
        unsigned char q[0x10] = {0}; api->process_event(a, fVol, q);
        if (fPause) { q[0] = 1; api->process_event(a, fPause, q); }
    };
    for (int k : o) if (k >= 0) mute(get<uintptr_t>(e + k));
    uintptr_t es = oES >= 0 ? get<uintptr_t>(e + oES) : 0;   // air10: the diesel itself (one loop per rpm band): it played under ours
    int nm = 0;
    if (aliveObj(es)) for (int k : oArr) if (k >= 0) {
        uintptr_t d = get<uintptr_t>(es + k); const int n = get<int>(es + k + 8);
        for (int i = 0; d && i < n && i < 32; i++, nm++) mute(get<uintptr_t>(d + 8ull * i));
    }
    static bool said = false;
    if (!said && nm) { said = true; MT_LOG("aircraft sound: %d loops of the base truck's engine silenced", nm); }
}
// what every craft near the camera sounds like right now, for the mixer (once a tick)
static void feedSound() {
    V cam{}, right{};
    std::vector<snd::Src> f;
    if (cameraAt(&cam, &right)) for (auto& kv : crafts) {
        Craft& h = kv.second;
        if (!alive(h.v)) continue;
        const int own = (h.pf ? h.pf : h.hp)->sound; if (own == -1) continue;   // it keeps its own engine sound
        const V d = vec(h.v.o, fLoc) - cam; const double dist = len(d) / 100, rpm = h.flooded ? 0 : h.left ? (std::max)(rpmOf(h.v.o), 2000.0) : rpmOf(h.v.o);
        if (h.flooded) muteTruck(h);
        if (dist > snd::kReach[snd::ROTOR] + 100 || (h.spool < 0.01 && rpm < 60)) continue;
        snd::Src s; s.key = h.v.o; s.dist = dist; s.rpm = rpm; s.rot = h.spool; s.pan = dot(d, right) / (std::max)(len(d), 1.0);
        s.type = own >= 0 ? (decltype(s.type))own : h.kind == HELI ? snd::ROTOR : h.pf && h.pf->sec == "Airliner" ? snd::TURBOPROP : snd::PISTON;
        s.load = h.kind == HELI ? h.coll : powerOf(h) * h.live;
        const V vel = vec(h.v.o, fVel); s.dop = clampd(1 / (1 + dot(vel, unit(d)) / 34300), 0.7, 1.4);
        const double x = -dot(d, vec(h.v.o, fFwd)), y = -dot(d, vec(h.v.o, fRight)), z = -dot(d, vec(h.v.o, fUp));   // the camera in the craft's frame
        s.inside = s.type == snd::ROTOR ? x > -450 && x < 560 && fabs(y) < 145 && z > 50 && z < 340 : s.type == snd::TURBOPROP ? x > -1450 && x < 1100 && fabs(y) < 155 && z > 120 && z < 620
                                                                                                  : x > -200 && x < 260 && fabs(y) < 75 && z > 60 && z < 260;
        if (s.inside) s.dop = 1;
        f.push_back(s);
        muteTruck(h);
    }
    std::sort(f.begin(), f.end(), [](const snd::Src& a, const snd::Src& b) { return a.dist < b.dist; });
    if (f.size() > snd::NV) f.resize(snd::NV);
    snd::muted = !gameFocused();
    std::lock_guard<std::mutex> g(snd::mx); snd::feed.swap(f); snd::feedAt = GetTickCount64();
}
// ---- air9: the instrument panel's sizes ----
// The panel's sockets came out of Blender's FBX at scale 100, and the game hangs its needles on them: 3.5 m needles in every
// cockpit. The sockets are put right in memory (vanilla's needle rotation, a scale that makes each needle reach 78 % of its
// dial), and a needle already made at the wrong size is resized.
struct GaugeFit { const char* sock; double dialR, reach, niddle; };   // dial radius cm (make_dash2.py), the game's needle mesh reach at scale 1, the blueprint's NiddleScale
static const GaugeFit kGauges[] = {{"Niddle_Speed", 8.2, 4.4, 0.8}, {"Niddle_RPM", 8.2, 4.4, 0.7}, {"Niddle_Fuel", 5.0, 2.2, 0.8}, {"Niddle_Temp", 5.0, 2.2, 0.8}};
static double sockScale(const GaugeFit& g) { return 0.78 * g.dialR / (g.reach * g.niddle); }
static const GaugeFit* gaugeOf(const std::string& n) { for (auto& g : kGauges) if (lower(n) == lower(g.sock)) return &g; return nullptr; }
static void fixGauges() {
    static double next = 0;
    if (now_s < next) return;
    next = now_s + 1;
    static uintptr_t cS = api->find_object("Class", "StaticMeshSocket", "/Script/Engine");
    static const int oN = cS ? off(cS, "SocketName") : -1, oR = cS ? off(cS, "RelativeRotation") : -1, oK = cS ? off(cS, "RelativeScale") : -1;
    static uintptr_t fGet = api->find_object("Function", "K2_GetComponentScale", "SceneComponent"), fSet = api->find_object("Function", "SetWorldScale3D", "SceneComponent");
    static const int pNew = fSet ? off(fSet, "NewScale") : -1, oAS = cPrim ? off(cPrim, "AttachSocketName") : -1;
    std::vector<Ref> so; { std::lock_guard<std::mutex> g(lock); so = dashSockets; }
    if (oN >= 0 && oR >= 0 && oK >= 0) for (auto& r : so) {
        if (!alive(r)) continue;
        const GaugeFit* g = gaugeOf(fname(r.o + oN));
        const double k = g ? sockScale(*g) : 1, was = get<double>(r.o + oK), sc[3] = {k, k, k}, rot[3] = {0, -90, -90};   // vanilla Dashboard_01's needle sockets
        if (fabs(was - k) < 1e-3) continue;
        wr(r.o + oK, sc, 24);
        if (g) wr(r.o + oR, rot, 24);
        MT_LOG("instruments: socket %s scale %.1f -> %.2f", fname(r.o + oN).c_str(), was, k);
    }
    if (fGet && fSet && pNew >= 0 && oAS >= 0) for (auto& kv : crafts) for (auto& p : kv.second.parts) {
        if (p.role != R_GAUGE || !alive(p.c)) continue;
        const GaugeFit* g = gaugeOf(fname(p.c.o + oAS));
        const double want = g ? sockScale(*g) * g->niddle : 1, is = vec(p.c.o, fGet).x;
        if (is > 0 && fabs(is / want - 1) < 0.1) continue;
        unsigned char q[0x40] = {0}; double k[3] = {want, want, want}; memcpy(q + pNew, k, 24);
        api->process_event(p.c.o, fSet, q);
        MT_LOG("instruments: needle %s was drawn at scale %.1f, now %.2f", fname(p.c.o + oAS).c_str(), is, want);
    }
}
static void runLights(Craft& h);
static bool engineOn(const Craft& h);
static double liftShare(double s);
// air10: one timeline for the gear, t 0 = up .. 1 = down: the doors move in its first 30 %, the legs only after. So down =
// doors open, then the wheels out; up = wheels in, then the doors close, also when K reverses it half way
static double gearDoors(double t) { return smooth01(t / 0.3); }
static double gearLegs(double t) { return smooth01((t - 0.3) / 0.7); }   // 1 = out
// where a part of the cockpit sits in the blueprint: read once per component, before anything of ours moved it
static bool ctlHome(const Part& p, V* at) {
    static std::unordered_map<uintptr_t, std::pair<int, V>> seen;
    if (!alive(p.c) || oRelLoc < 0) return false;
    auto& s = seen[p.c.o]; if (s.first != p.c.idx + 1) { s.first = p.c.idx + 1; memcpy(&s.second, (void*)(p.c.o + oRelLoc), 24); }
    *at = s.second; return true;
}
static bool ctlHome(const Craft& h, int role, V* at) { for (auto& p : h.parts) if (p.role == role) return ctlHome(p, at); return false; }
static void moveCtl(const Part& p, double x, double y, double z, double pitch, double roll) { V b; if (ctlHome(p, &b)) { relLoc(p.c, b.x + x, b.y + y, b.z + z); turn(p, pitch, 0, roll); } }
static double colDeg(const Craft& h) { return h.defl[1] > 0 ? 10 * h.defl[1] : 12 * h.defl[1]; }   // S = back, W = forward
namespace flight { static void blur(Craft& h); static void panel(Craft& h); }
// 28 Dec (the user: the front wheel goes through the asphalt): the drawn tyres were fixed to the body, so the springs' sag, braking and the pull of the
// tyres under power all showed as tyre inside the ground. Now each drawn leg slides along the body's up axis until its tyre stands on what is under it.
static const double kLegMax = 12, kLegHang = 4;      // cm: the springs' whole travel; how far a leg hangs with nothing under it
static void underFit(double dn, double dm, double xn, double xm, double* z, double* deg) { const double t = (dn - dm) / (xn - xm); *z = dm - t * xm; *deg = atan(t) / D2R; }
static void legsOnGround(Craft& h, double dt) {
    const Profile* P = h.pf ? h.pf : h.hp; if (!P || P->data) return;      // another author's model: its origin need not be at its tyres
    V w[3]; double r[3] = {0, 0, 0}, mz[3] = {0, 0, 0}; int n[3] = {0, 0, 0}; double lo = 1e9, hi = -1e9;
    static uintptr_t fSc = api->find_object("Function", "K2_GetComponentScale", "SceneComponent"); if (!fSc) return;
    for (int pass = 0; pass < 2; pass++) for (auto& p : h.parts) { V b; if (p.role != R_WHEEL || !ctlHome(p, &b)) continue;      // the wheels' places in the blueprint
        if (!pass) { lo = (std::min)(lo, b.x); hi = (std::max)(hi, b.x); continue; }
        const int k = b.x > (lo + hi) / 2 ? 0 : b.y < 0 ? 1 : 2; w[k] = w[k] + b; n[k]++; r[k] = vec(p.c.o, fSc).z * 50; mz[k] = b.z; }
    if (!n[0] || !n[1] || !n[2] || hi - lo < 50) return;
    const V at = vec(h.v.o, fLoc), f = vec(h.v.o, fFwd), rt = vec(h.v.o, fRight), u = vec(h.v.o, fUp); const bool out = !h.hasGear || h.gearT > 0.999;
    if (now_s >= h.nextLeg) {      // standing still: twice a second is enough
        h.nextLeg = len(vec(h.v.o, fVel)) < 3 ? now_s + 0.5 : 0;
        for (int k = 0; k < 3; k++) { w[k] = w[k] * (1.0 / n[k]); V g; const V q = at + f * w[k].x + rt * w[k].y;
            const bool hit = out && u.z > 0.7 && trace(h.v.o, q + u * 45, q - u * 15, &g); if (!k) h.legsDown = hit; else h.legsDown = h.legsDown && hit;
            h.legWant[k] = !out ? 0 : hit ? clampd(dot(g - q, u), -kLegHang, kLegMax) : -kLegHang; }
    } else for (int k = 0; k < 3; k++) w[k] = w[k] * (1.0 / n[k]);
    for (int k = 0; k < 3; k++) h.legD[k] += (h.legWant[k] - h.legD[k]) * (1 - exp(-25 * dt));
    double drawn[3] = {1e9, 1e9, 1e9};      // the drawn tyre over the ground after the move, for the log
    static uintptr_t fF = api->find_object("Function", "GetForwardVector", "SceneComponent"), fU = api->find_object("Function", "GetUpVector", "SceneComponent");
    const bool say = out && now_s >= h.legLog && h.legsDown;
    for (auto& p : h.parts) { V b; const bool uc = p.role == R_UNDER; if ((!uc && p.role != R_NOSEGEAR && p.role != R_MAINGEAR) || !ctlHome(p, &b)) continue;
        const int k = p.role == R_NOSEGEAR ? 0 : p.side == 'L' ? 1 : 2; double z = h.legD[k], deg = 0;
        if (uc) { underFit(h.legD[0], (h.legD[1] + h.legD[2]) / 2, w[0].x, w[1].x, &z, &deg); turn(p, deg, 0, 0); }
        relLoc(p.c, b.x, b.y, b.z + z);
        if (say && fF && fU) for (int i = 0; i < 3; i++) if (uc || i == k) { const V q = vec(p.c.o, fCompLoc) + (uc ? vec(p.c.o, fF) * (w[i].x - b.x) : V{}) - (uc ? vec(p.c.o, fU) : u) * b.z, a = at + f * w[i].x; drawn[i] = dot(q - a, u) - h.legWant[i]; } }
    if (say) { h.legLog = now_s + (len(vec(h.v.o, fVel)) < 3 ? 60 : 3);
        double c[3]; for (int k = 0; k < 3; k++) c[k] = r[k] + kLegMax - (mz[k] - h.legWant[k]);      // the wheel's mount over the ground against its free length
        MT_LOG("wheels %s: pitch %.2f, %.0f km/h%s; body lets the tyres %.1f nose, %.1f left, %.1f right cm into the ground; drawn tyres now %+.1f %+.1f %+.1f cm over it; springs pressed %.1f %.1f %.1f of %.0f cm",
               objName(classOf(h.v.o)).c_str(), asin(clampd(f.z, -1, 1)) / D2R, len(vec(h.v.o, fVel)) * 0.036, h.brakes ? ", brakes" : "", h.legWant[0], h.legWant[1], h.legWant[2], drawn[0], drawn[1], drawn[2], c[0], c[1], c[2], kLegMax); }
}
static void animate(Craft& h, double dt) {
    uintptr_t v = h.v.o;
    const bool engOn = engineOn(h);
    if (h.kind == HELI) {   // rotor: idles with the collective down, full speed from a quarter lever up
        const double want = engOn ? kRotorIdle + (1 - kRotorIdle) * smooth01(h.level / 0.25) : h.autoro;
        const double down = h.flooded ? 15 : engOn ? 1 : 0.5 + 1.5 * h.coll;   // engine off: the blades' drag slows it, more with collective pulled
        h.spool = want > h.spool ? (std::min)(want, h.spool + dt / kSpoolUp) : (std::max)(want, h.spool - down * dt / kSpoolDown);
        h.eng = engOn ? 1 : h.spool;
    } else if (h.pf) {      // the engine model: idle .. full by the lever, spooling both ways
        const double want = engOn ? h.pf->idle + (1 - h.pf->idle) * h.level : 0.0;
        h.eng = want > h.eng ? (std::min)(want, h.eng + dt / h.pf->engUp) : (std::max)(want, h.eng - (h.flooded ? 4 : 1) * dt / h.pf->engDown);
        h.spool = h.eng;
    }
    spin(h);
    const Profile* P = h.pf ? h.pf : h.hp;
    h.flap += clampd(h.flapSet - h.flap, -dt / 5, dt / 5);   // 2.5 s a step
    if (h.hasGear) {
        double rate = dt / (std::max)(P->gearTime, 0.5);
        h.gearT = h.gearDown ? (std::min)(1.0, h.gearT + rate) : (std::max)(0.0, h.gearT - rate);
    }
    runLights(h); flight::blur(h);
    const double up = 1 - gearLegs(h.gearT), doors = gearDoors(h.gearT); legsOnGround(h, dt);
    for (auto& p : h.parts) {
        const double sd = p.side == 'R' ? 1 : p.side == 'L' ? -1 : 0;
        switch (p.role) {
        case R_NOSEGEAR: if (P) turn(p, P->noseUp * up, h.defl[3] * P->steerDeg * (1 - up), 0); break;
        case R_MAINGEAR: if (P) turn(p, P->mainUp * up, 0, 0); break;
        case R_DOOR: if (P) turn(p, 0, 0, (p.side == 'A' ? -1 : 1) * P->doorOpen * doors); break;
        // surfaces, pivot on the hinge, +X forward: a trailing edge goes UP with a negative pitch, RIGHT with a negative yaw
        case R_AIL: if (P) turn(p, sd * -h.defl[0] * P->ailDeg, 0, 0); break;
        case R_FLAPERON: if (P) turn(p, sd * -h.defl[0] * P->ailDeg + h.flap * P->flapDeg, 0, 0); break;      // roll right: right aileron up, left down
        case R_ELEV: if (P) turn(p, -h.defl[1] * P->elevDeg, 0, 0); break;         // nose up: trailing edge up
        case R_RUD: if (P) turn(p, 0, -h.defl[2] * P->rudDeg, 0); break;           // yaw right: trailing edge right
        case R_FLAP: if (P) turn(p, h.flap * P->flapDeg, 0, 0); break;             // flaps: trailing edge down
        case R_CAM: {
            const double* c = P->camSet ? P->cam : !h.pf && h.hp == &heliP && kHeliCamSet ? kHeliCam : nullptr;
            if (c && !h.camDone) { relLoc(p.c, c[0], c[1], c[2]); h.camDone = true; MT_LOG("aircraft %s: cockpit camera at %.0f %.0f %.0f", objName(classOf(v)).c_str(), c[0], c[1], c[2]); }
            break;
        }
        // air18: the pilot's controls (air27/leversweep.py: the travel that touches nothing). UE: pitch + tips a column back and lifts a lever's front, roll + is clockwise to the pilot
        case R_YOKE: moveCtl(p, -5 - 5 * h.defl[1], 0, 0, 0, 75 * h.defl[0]); break;
        case R_COLUMN: turn(p, colDeg(h), 0, 0); break;
        case R_WHEELYOKE: { V c; if (ctlHome(h, R_COLUMN, &c)) { V b; if (ctlHome(p, &b)) { const double a = colDeg(h) * D2R, x = b.x - c.x, z = b.z - c.z; relLoc(p.c, c.x + x * cos(a) - z * sin(a), b.y, c.z + z * cos(a) + x * sin(a)); turn(p, colDeg(h), 0, 60 * h.defl[0]); } } break; }
        case R_PEDAL: turn(p, sd * -14 * h.defl[2], 0, 0); break;
        case R_LEVER: turn(p, 18 - 36 * h.level, 0, 0); break;
        case R_KNOB: moveCtl(p, -5 * (1 - h.level), 0, 0, 0, 0); break;
        case R_STICK: turn(p, -12 * h.defl[1], 0, 8 * h.defl[0]); break;
        case R_COLL: turn(p, -14 + 18 * h.level, 0, 0); break;
        case R_GUARD: {      // solid with the gear out only: a belly landing must not stand on them
            static uintptr_t fEn = api->find_object("Function", "SetCollisionEnabled", "PrimitiveComponent");
            const int solid = !h.hasGear || up < 0.02;
            if (fEn && p.solid != solid && alive(p.c)) { p.solid = solid; unsigned char q[0x10] = {0}; q[0] = solid ? 2 : 0; api->process_event(p.c.o, fEn, q); }   // PhysicsOnly / NoCollision
            break;
        }
        case R_WHEEL:
            if (h.hasGear && P) {   // the physics wheels go up into the body with the legs (belly landing without them)
                if (!p.based && alive(p.c) && oRelLoc >= 0) { memcpy(p.base, (void*)(p.c.o + oRelLoc), 24); p.based = true; }
                if (p.based) relLoc(p.c, p.base[0], p.base[1], p.base[2] + P->gearLift * up);
            }
            break;
        }
    }
}

#include "heli_cargo.hpp"

// ---- keys the game must not see while we fly (air2: Ctrl also made the character jump) ----
static bool kPilot = false, kWheel = false; static volatile LONG wheelSteps = 0;   // [General] WheelThrottle: the mouse wheel moves the throttle / collective, 5 % a step
static double wheelTurned() { return InterlockedExchange(&wheelSteps, 0) / 120.0; }
static WNDPROC keyOld = nullptr; static HWND keyWnd = nullptr;
// air5 (the user's choice): yaw / rudder on [ and ] (the game binds them to world-map zoom only)
static int kYawL = VK_OEM_4, kYawR = VK_OEM_6;
static std::string keyName(int vk) {
    if ((vk >= 'A' && vk <= 'Z') || (vk >= '0' && vk <= '9')) return std::string(1, (char)vk);
    if (vk >= VK_F1 && vk <= VK_F12) return "F" + std::to_string(vk - VK_F1 + 1);
    // air7: the key's label on THIS keyboard layout (the user's layout put "[" elsewhere and they pressed "/", the game's look-back)
    wchar_t w[32] = {0};
    if (GetKeyNameTextW((LONG)(MapVirtualKeyW(vk, MAPVK_VK_TO_VSC) << 16), w, 32) > 0) {
        char b[32] = {0}; WideCharToMultiByte(CP_UTF8, 0, w, -1, b, sizeof b, nullptr, nullptr);
        if (b[0]) return b;
    }
    switch (vk) { case VK_OEM_1: return ";"; case VK_OEM_4: return "["; case VK_OEM_6: return "]"; case VK_OEM_7: return "'"; case VK_OEM_PLUS: return "="; case VK_OEM_5: return "\\"; case VK_OEM_COMMA: return ","; case VK_OEM_PERIOD: return "."; }
    char b[16]; snprintf(b, sizeof b, "key %d", vk); return b;
}
static int lookBackVk() { static int v = [] { SHORT k = VkKeyScanW(L'/'); return k == -1 ? VK_OEM_2 : (k & 0xFF); }(); return v; }
static bool ours(WPARAM w) { return w == 'W' || w == 'S' || w == (WPARAM)lookBackVk() || w == VK_SHIFT || w == VK_CONTROL || w == VK_SPACE || w == (WPARAM)kYawL || w == (WPARAM)kYawR || w == (WPARAM)kGearKey || w == (WPARAM)kFlapKey || w == (WPARAM)kFlapUpKey || w == (WPARAM)kLevelKey || w == (WPARAM)kDoorKey; }
static LRESULT CALLBACK keyProc(HWND hw, UINT m, WPARAM w, LPARAM l) {
    // air10: a key that was already down when we took over keeps its key-up, or the game would hold it (walk, sprint, jump) for ever
    static bool eaten[256];
    if (m == WM_KEYDOWN && w < 256 && kPilot && !typing::busy() && ours(w) && (eaten[w] || !(l & 0x40000000))) { eaten[w] = true; return 0; }
    if (m == WM_KEYUP && w < 256 && eaten[w]) { eaten[w] = false; return 0; }
    if (m == WM_MOUSEWHEEL && kPilot && kWheel && !typing::busy()) { InterlockedExchangeAdd(&wheelSteps, GET_WHEEL_DELTA_WPARAM(w)); return 0; }
    return CallWindowProcW(keyOld, hw, m, w, l);
}
static void keyHook(bool on) {
    kPilot = on && kSwallowKeys;
    if (kPilot && !keyWnd) {
        HWND hw = GetForegroundWindow(); DWORD pid = 0; GetWindowThreadProcessId(hw, &pid);
        if (!hw || pid != GetCurrentProcessId()) return;
        keyOld = (WNDPROC)SetWindowLongPtrW(hw, GWLP_WNDPROC, (LONG_PTR)keyProc);
        if (keyOld) { keyWnd = hw; MT_LOG("aircraft: Shift/Ctrl/Space and %s/%s/%s/%s are the aircraft's while flying", keyName(kYawL).c_str(), keyName(kYawR).c_str(), keyName(kFlapKey).c_str(), keyName(kGearKey).c_str()); }
    } else if (!kPilot && keyWnd) {   // removed if still outermost, else it stays as a pass-through (kPilot false)
        if (IsWindow(keyWnd) && (WNDPROC)GetWindowLongPtrW(keyWnd, GWLP_WNDPROC) == keyProc) { SetWindowLongPtrW(keyWnd, GWLP_WNDPROC, (LONG_PTR)keyOld); keyWnd = nullptr; }
    }
}

// ---- navigation lights (25 Dec 2026): red left tip, green right tip, white tail, red flashing beacon(s); on while the
// engine runs. Point lights added to the vehicle actor on every machine that sees it (local components, never replicated).
static uintptr_t cPointLight, fLightI, fLightC, fLightR, fLightU, fShadows;
struct NavLight { double x, y, z; int kind; };
static std::vector<NavLight> navFor(const Craft& h) {   // on the models' own lenses (their nav_light calls, vehicle frame, cm)
    const Profile* lp = h.pf ? h.pf : h.hp; const std::wstring& w = lp->lights;
    std::vector<NavLight> own; NavLight n;
    for (size_t i = 0; i < w.size(); i = w.find(L';', i) == std::wstring::npos ? w.size() : w.find(L';', i) + 1)
        if (swscanf(w.c_str() + i, L"%lf,%lf,%lf,%d", &n.x, &n.y, &n.z, &n.kind) == 4 && n.kind >= 0 && n.kind <= 4) own.push_back(n);
    if (lp->data) return own;
    if (!own.empty()) {   // air27 (the user): red and green take turns, no light on top; the installed aircraft.ini still lists beacons and strobes
        own.erase(std::remove_if(own.begin(), own.end(), [](const NavLight& l) { return l.kind >= 3; }), own.end());
        return own;
    }
    if (h.kind == HELI) return {{8, -192, 105, 0}, {8, 192, 105, 1}, {-1140, 0, 355, 2}};
    if (h.pf && h.pf->sec == "Airliner") return {{300, -1660, 330, 0}, {300, 1660, 330, 1}};
    return {{185, -672, 278, 0}, {185, 672, 278, 1}};
}
static uintptr_t pointLight(uintptr_t v, V at, float reach, const float* col, uintptr_t cls = 0, const double* rot = nullptr) {   // dark until it is given an intensity, in candelas
    if (!cls) cls = cPointLight;
    if (!cls || !fAddComp || !fFinishComp || !fLightI) return 0;
    double xf[12] = {0, 0, 0, 1, at.x, at.y, at.z, 0, 1, 1, 1, 0}; if (rot) memcpy(xf, rot, 32);
    alignas(16) unsigned char p[0x100] = {0};
    memcpy(p + off(fAddComp, "Class"), &cls, 8); memcpy(p + off(fAddComp, "RelativeTransform"), xf, 96); p[off(fAddComp, "bDeferredFinish")] = 1;
    api->process_event(v, fAddComp, p);
    const uintptr_t c = get<uintptr_t>((uintptr_t)p + off(fAddComp, "ReturnValue"));
    if (!c) return 0;
    if (fShadows) { unsigned char q[0x10] = {0}; api->process_event(c, fShadows, q); }
    alignas(16) unsigned char f[0x100] = {0};
    memcpy(f + off(fFinishComp, "Component"), &c, 8); memcpy(f + off(fFinishComp, "RelativeTransform"), xf, 96);
    api->process_event(v, fFinishComp, f);
    unsigned char q[0x20] = {0};
    if (fLightU) { q[0] = 1; api->process_event(c, fLightU, q); }   // candelas (a made light defaults to unitless)
    if (fLightR) { memset(q, 0, sizeof q); memcpy(q, &reach, 4); api->process_event(c, fLightR, q); }
    if (fLightC) { memset(q, 0, sizeof q); memcpy(q, col, 16); q[16] = 1; api->process_event(c, fLightC, q); }
    return c;
}
static void shine(uintptr_t c, float cd) { unsigned char q[0x20] = {0}; memcpy(q, &cd, 4); api->process_event(c, fLightI, q); }
// a thin spot out to the side and down: half cone 9 degrees, 7 m. It looks away from the hull, so none of it gets inside.
static const double kSideDown = 25, kSideCone = 9; static const float kSideReach = 700, kSideCd = 5;
static void sideAim(bool right, double q[4]) { const double y = (right ? 90 : -90) * D2R / 2, p = -kSideDown * D2R / 2; q[0] = sin(p) * sin(y); q[1] = -sin(p) * cos(y); q[2] = cos(p) * sin(y); q[3] = cos(p) * cos(y); }   // FRotator(pitch, yaw, 0) -> quaternion
static uintptr_t sideSpot(uintptr_t v, V at, bool right, const float* col) {
    static uintptr_t cS = api->find_object("Class", "SpotLightComponent", "/Script/Engine"), fO = api->find_object("Function", "SetOuterConeAngle", "SpotLightComponent"), fI = api->find_object("Function", "SetInnerConeAngle", "SpotLightComponent");
    if (!cS || !fO || !fI) return 0;
    double q[4]; sideAim(right, q); const uintptr_t c = pointLight(v, at, kSideReach, col, cS, q); if (!c) return 0;
    unsigned char a[0x10] = {0}; float d = (float)kSideCone; memcpy(a, &d, 4); api->process_event(c, fO, a); d = (float)kSideCone * 0.4f; memcpy(a, &d, 4); api->process_event(c, fI, a);
    return c;
}
// red, then green, 1.6 s for both; the other one fully dark (air28: a 12 % rest still read as lit at night). The glass runs on the same clock (material M_Air_LitNav, air27/w_nav_alt.py).
static double sideBeat(double t, bool right) { return clampd(2 * sin(t * 2 * 3.14159265 / 1.6) * (right ? -1 : 1), 0, 1); }
static void makeLights(Craft& h) {
    h.lightsMade = true;
    for (auto& n : navFor(h)) {
        const bool own = !(h.pf ? h.pf : h.hp)->data;   // the hull stops none of these lights: they look away from it, or their reach ends before the cabin (air27/insidelight.py)
        const float col[3][4] = {{1, 0.05f, 0.03f, 1}, {0.05f, 1, 0.15f, 1}, {1, 1, 0.95f, 1}};
        if (const uintptr_t c = own && n.kind < 2 ? sideSpot(h.v.o, {n.x, n.y, n.z}, n.kind == 1, col[n.kind]) : pointLight(h.v.o, {n.x, n.y, n.z}, 150.f, col[n.kind == 3 ? 0 : n.kind == 4 ? 2 : n.kind])) h.lights.push_back({refOf(c), n.kind});
    }
    MT_LOG("aircraft %s: %zu outside lights (red and green in turn, none on top)", objName(classOf(h.v.o)).c_str(), h.lights.size());
}
// air21 (28 Dec: the panels glow, the cabin stays dark): the ceiling spots of the pak give 1.4 cd, aimed at the floor. One round light under each, 55 cm down, fills walls, seats and floor.
// air27 (the user: "it lights everything around"): the reach ends at each cabin's own walls and floor (air27/cabinlight.py); 6 cd at night, up to 200 by day.
static const double kFillDown = 55, kFillReach[3] = {175, 110, 250} /* helicopter, light plane, big planes */; static float kFillCd = 6;
// by day 6 cd is lost (the game's sun has 20,000-55,000 lux), so the lamps follow the sun a little: 1/250 of its lux in candelas on top, none of it once the sun is down.
static float sunLux(uintptr_t v) {
    static uintptr_t cSky = api->find_object("Class", "MTSunSky", "/Script/MotorTown"), cL = api->find_object("Class", "LightComponentBase", "/Script/Engine"), fF = api->find_object("Function", "GetForwardVector", "SceneComponent");
    static const int oI = cL ? off(cL, "Intensity") : -1; static Ref sky; static double next = 0; static float lux = 0;
    if (now_s < next || oI < 0 || !fF) return lux;
    next = now_s + 1;
    if (!alive(sky)) { auto a = actorsOf(cSky, v); sky = a.empty() ? Ref{} : refOf(a[0]); }
    const int oS = alive(sky) ? off(classOf(sky.o), "DirectionalLight_Sun2") : -1; const uintptr_t sun = oS >= 0 ? get<uintptr_t>(sky.o + oS) : 0;
    if (!sun) return lux = 0;
    return lux = (float)(clampd(-vec(sun, fF).z / 0.17, 0, 1) * clampd(get<float>(sun + oI), 0, 60000));   // full from 10 degrees up
}
static float cabinCd(float night, float sun) { return night + sun / 250; }
static void cabinFill(Craft& h, bool on) {
    const float cd = on ? cabinCd(kFillCd, sunLux(h.v.o)) : 0;
    if (cd == h.fillCd || (on && h.fillCd > 0 && fabs(cd - h.fillCd) < 0.05 * h.fillCd)) return;
    h.fillCd = cd;
    if (on && h.fills.empty()) {
        const float warm[4] = {1, 0.93f, 0.82f, 1}; const V o = vec(h.v.o, fLoc), f = vec(h.v.o, fFwd), r = vec(h.v.o, fRight), u = vec(h.v.o, fUp);
        for (auto& p : h.parts) if (p.role == R_CABIN && alive(p.c)) { const V d = vec(p.c.o, fCompLoc) - o; if (const uintptr_t c = pointLight(h.v.o, {dot(d, f), dot(d, r), dot(d, u) - kFillDown}, (float)(std::min)(kFillReach[h.kind == HELI ? 0 : h.pf && h.pf->sec == "Cessna" ? 1 : 2], dot(d, u) - kFillDown - 40 /* over the ground */), warm)) h.fills.push_back(refOf(c)); }
        MT_LOG("aircraft %s: %zu cabin lights of %.0f cd", objName(classOf(h.v.o)).c_str(), h.fills.size(), cd);
    }
    for (auto& c : h.fills) if (alive(c)) shine(c.o, cd);
}
// air25 (the user: "lit up, but they don't provide light"): the helicopter's cabin lamps are drawn in its cabin mesh with a material that always glows. Off = the plain painted material of the same mesh.
static void lampGlass(Craft& h, uintptr_t inner, bool on) {
    static uintptr_t fN = api->find_object("Function", "GetNumMaterials", "PrimitiveComponent"), fG = api->find_object("Function", "GetMaterial", "PrimitiveComponent"), fS = api->find_object("Function", "SetMaterial", "PrimitiveComponent");
    static uintptr_t lit = 0, plain = 0;
    if (h.lensOn == (int)on || !fN || !fG || !fS) return;
    h.lensOn = on; int n = 0; api->process_event(inner, fN, &n); std::vector<std::pair<int, uintptr_t>> m;
    for (int i = 0; i < n && i < 32; i++) { unsigned char q[0x20] = {0}; memcpy(q + off(fG, "ElementIndex"), &i, 4); api->process_event(inner, fG, q); m.push_back({i, get<uintptr_t>((uintptr_t)q + off(fG, "ReturnValue"))}); }
    int lens = -1; for (auto& e : m) if (e.second) { const std::string s = objName(e.second); if (s == "M_Air_Lens") { lit = e.second; h.lens = e.first; } else if (s == "M_Air_VC") plain = e.second; }
    lens = h.lens; const uintptr_t want = on ? lit : plain;
    if (lens < 0 || !aliveObj(want)) return;   // the planes' lamps have a glowing part of their own
    unsigned char q[0x20] = {0}; memcpy(q + off(fS, "ElementIndex"), &lens, 4); memcpy(q + off(fS, "Material"), &want, 8); api->process_event(inner, fS, q);
}
// air25 (the user: the spotlights shine through the hull on the dashboard): the game hangs a helper spot of its own (FogLight: 65 degrees to each side, 20 m, no shadows) on every low-beam lamp of
// the vehicle you drive (exe+0x6216840). The planes' lamps sit in the wings behind the nose, so it lit cockpit and cabin from behind. It gets the lamp's own narrow cone, once per helper made.
static void dimHelper(uintptr_t helper);
static void narrowHelper(uintptr_t lamp) {
    static uintptr_t cH = api->find_object("Class", "MTVehicleHeadLight", "/Script/MotorTown"), cS = api->find_object("Class", "SpotLightComponent", "/Script/Engine"), fO = api->find_object("Function", "SetOuterConeAngle", "SpotLightComponent");
    static const int oF = cH ? off(cH, "FogLight") : -1, oO = cS ? off(cS, "OuterConeAngle") : -1; static bool said = false;
    if (oF < 0 || oO < 0 || !fO || !api->is_a(classOf(lamp), cH)) return;
    const uintptr_t helper = get<uintptr_t>(lamp + oF); if (!aliveObj(helper)) return;
    dimHelper(helper);
    const float cone = get<float>(lamp + oO), was = get<float>(helper + oO); if (was <= cone + 0.1f) return;
    unsigned char q[0x10] = {0}; memcpy(q, &cone, 4); api->process_event(helper, fO, q);
    if (!said) { said = true; MT_LOG("aircraft: the game's helper light on a lamp narrowed from %.0f to %.1f degrees", was, get<float>(helper + oO)); }
}
// air27 (the user: "an insane amount of light in front"): a vanilla car's lamp is 10 with a helper of 5; ours were 12 + 5 on low, and 25 more per landing lamp on high (reach x 2.5: 300 m).
// Now 4 + 1 a lamp on low, 8 more on high, never past 120 m. In memory, whatever the pak or the game's beam switch writes.
static const float kTaxiLamp = 4, kLampHelp = 1, kLandLamp = 8, kLampReach = 12000;
static void dim(uintptr_t c, float most) {
    static uintptr_t cL = api->find_object("Class", "LightComponentBase", "/Script/Engine"), cR = api->find_object("Class", "LocalLightComponent", "/Script/Engine");
    static const int oI = cL ? off(cL, "Intensity") : -1, oR = cR ? off(cR, "AttenuationRadius") : -1;
    if (!aliveObj(c) || oI < 0 || oR < 0) return;
    if (get<float>(c + oI) > most * 1.001f) shine(c, most);
    if (fLightR && get<float>(c + oR) > kLampReach * 1.001f) { unsigned char q[0x20] = {0}; memcpy(q, &kLampReach, 4); api->process_event(c, fLightR, q); }
}
// the interior light is the game's own switch, whatever key, pad button or wheel button it is on (Driving_InteriorLight): it writes ToggleFunctions[3] of the vehicle's state, which the game sends to everyone
static bool interiorSwitch(uintptr_t v) {
    static const int o = [] { uintptr_t s = api->find_object("ScriptStruct", "MTVehicleColdState", "/Script/MotorTown"); int a = cVeh ? off(cVeh, "NetLC_ColdState") : -1, b = s ? off(s, "ToggleFunctions") : -1; MT_LOG("aircraft: interior light %s", a >= 0 && b >= 0 ? "follows the game's own switch" : "NOT found in the game's vehicle state"); return a >= 0 && b >= 0 ? a + b : -1; }();
    const uintptr_t t = o >= 0 ? get<uintptr_t>(v + o) : 0; return t && get<int>(v + o + 8) > 3 && get<uint8_t>(t + 3);
}
static void dimHelper(uintptr_t helper) { dim(helper, kLampHelp); }
// air12: the lamps themselves glow (meshes Glow_*, hidden by the blueprint): nav lights, beacons and strobes while the engine turns,
// the landing lamps with the headlights. Their material flashes on the game's clock; the lights beside them follow the same beat.
static double beaconBeat(double t) { const double p = fabs(fmod(t / 1.2, 1.0) * 2 - 1), k = clampd(1 - p, 0, 1); return k * k * k; }
static double strobeBeat(double t) { const double p = fmod(t / 1.3, 1.0); return p <= 0.045 || (p >= 0.12 && p <= 0.165) ? 1 : 0; }
static int beamMode(uintptr_t v) {   // 0 off, 1 low, 2 high
    static const int o = [] { uintptr_t s = api->find_object("ScriptStruct", "MTVehicleColdState", "/Script/MotorTown"); int a = cVeh ? off(cVeh, "NetLC_ColdState") : -1, b = s ? off(s, "HeadLightMode") : -1; return a >= 0 && b >= 0 ? a + b : -1; }();
    return o >= 0 ? get<uint8_t>(v + o) : 0;
}
static bool headlightsOn(uintptr_t v) { const int m = beamMode(v); return m == 1 || m == 2; }
static double gameTime(uintptr_t v) {
    static uintptr_t f = api->find_object("Function", "GetGameTimeInSeconds", "KismetSystemLibrary");
    if (!f) return now_s;
    unsigned char q[0x20] = {0}; memcpy(q + off(f, "WorldContextObject"), &v, 8); api->process_event(sysCDO, f, q);
    double t; memcpy(&t, q + off(f, "ReturnValue"), 8); return std::isfinite(t) ? t : now_s;
}
static void showLamp(uintptr_t c, bool on) {
    static uintptr_t fIs = api->find_object("Function", "IsVisible", "SceneComponent"), fSet = api->find_object("Function", "SetVisibility", "SceneComponent"); static const int pV = fSet ? off(fSet, "bNewVisibility") : -1;
    if (!fIs || pV < 0) return;
    unsigned char q[0x10] = {0}; api->process_event(c, fIs, q); if ((q[0] != 0) == on) return;
    memset(q, 0, sizeof q); q[pV] = on; api->process_event(c, fSet, q);
}
static void runLights(Craft& h) {
    if (!h.lightsMade) makeLights(h);
    const bool own = !(h.pf ? h.pf : h.hp)->data, cabin = interiorSwitch(h.v.o); const int beam = beamMode(h.v.o);
    if (cabin != h.cabin) { h.cabin = cabin; MT_LOG("%s: cabin light %s", objName(classOf(h.v.o)).c_str(), cabin ? "on" : "off"); }
    if (own) cabinFill(h, cabin);
    if (own) for (auto& p : h.parts) {
        if (p.role == R_CABIN && alive(p.c)) showLamp(p.c.o, cabin);
        else if (p.role == R_INNER && alive(p.c)) lampGlass(h, p.c.o, cabin);
        else if (p.role == R_TAXILAMP && beam && alive(p.c)) { dim(p.c.o, kTaxiLamp); narrowHelper(p.c.o); }
        else if (p.role == R_LANDLAMP && beam && alive(p.c)) { dim(p.c.o, kLandLamp); if (beam == 1) showLamp(p.c.o, false); }   // the game lights a high-beam lamp on low too (boats.cpp beams)
    }
    static uintptr_t fHide = api->find_object("Function", "SetHiddenInGame", "SceneComponent");
    const bool on = h.spool > 0.3 && !h.flooded, head = headlightsOn(h.v.o);
    for (auto& p : h.parts) {
        const int show = p.side == 'L' ? head : p.side == 'C' ? cabin : (p.side == 'S' || p.side == 'B') && own ? false : on || (p.side == 'N' && own && !h.flooded);   // air27: no light on top, the side lights always
        if (p.role != R_GLOW || p.shown == show || !alive(p.c) || !fHide) continue;
        p.shown = show;
        unsigned char q[0x10] = {0}; q[off(fHide, "NewHidden")] = !show; api->process_event(p.c.o, fHide, q);
    }
    const bool always = own && !h.flooded; const double t = on || always ? gameTime(h.v.o) : 0;
    for (auto& l : h.lights) {
        if (!alive(l.first)) continue;
        float cd = own && l.second < 2 ? (always ? kSideCd * (float)sideBeat(t, l.second == 1) : 0.f) : !on && !(always && l.second == 2) ? 0.f : l.second == 3 ? (float)(0.5 * beaconBeat(t)) : l.second == 4 ? (float)(1 * strobeBeat(t)) : 0.13f;   // candelas
        shine(l.first.o, cd);
    }
}

// common: push (dv, dw) as velocity-change impulses on the root
static void push(uintptr_t root, V dv, V dw) {
    if (!finite3(dv) || !finite3(dw)) return;
    api->process_event(root, fWake, nullptr);
    unsigned char iq[0x40] = {0};
    memcpy(iq + pImp, &dv, 24); iq[pImpVel] = 1;
    api->process_event(root, fImpulse, iq);
    unsigned char wq[0x40] = {0};
    memcpy(wq + pAng, &dw, 24); wq[pAngVel] = 1;
    api->process_event(root, fAngImp, wq);
}
static V angVel(uintptr_t root) { unsigned char aq[0x40] = {0}; api->process_event(root, fAngVel, aq); V om{}; memcpy(&om, aq + pAngVelRet, 24); return om; }
// the centre of mass where the aircraft balances on its gear (planes: just ahead of the main wheels), once
static void setCom(Craft& h, uintptr_t root, double wantX) {
    if (h.comDone || wantX > 1e8 || !fCom || !fSetCom) return;
    h.comDone = true;
    alignas(16) unsigned char q[0x40] = {0};
    api->process_event(root, fCom, q);
    V cw{}; memcpy(&cw, q + off(fCom, "ReturnValue"), 24);
    V at = vec(h.v.o, fLoc), f = vec(h.v.o, fFwd);
    double curX = dot(cw - at, f);
    alignas(16) unsigned char s[0x40] = {0};
    V offv{wantX - curX, 0, 0};
    memcpy(s + off(fSetCom, "CenterOfMassOffset"), &offv, 24);
    api->process_event(root, fSetCom, s);
    MT_LOG("%s: centre of mass x %.0f -> %.0f cm (offset %.0f)", objName(classOf(h.v.o)).c_str(), curX, wantX, offv.x);
}
// ---- water (air12, 27 Dec; the user: "why does the airplane engine work underwater?") ----
// the drawn sea where the island plugin tells it (its export BT_SeaSurface, swell included), else the flat ocean
static double seaAt(const V& p) {
    typedef double (*Fn)(double, double);
    static Fn fn = nullptr; static ULONGLONG at = 0;
    if (!fn) { const ULONGLONG t = GetTickCount64(); if (!at || t - at > 5000) { at = t; if (HMODULE m = GetModuleHandleW(L"mt_plugin_BoaterTown.dll")) fn = (Fn)GetProcAddress(m, "BT_SeaSurface"); if (fn) MT_LOG("aircraft: the drawn sea is the water"); } }
    { double lz; if (flight::lakeAt(p, &lz)) return lz; }
    if (!fn) return kSeaZ;
    const double z = fn(p.x, p.y);
    return z != 0 && fabs(z - kSeaZ) < 4000 ? z : kSeaZ;
}
struct Band { double z0, z1; };                       // the watertight body over the vehicle's origin, cm: where it floats and drags
static Band bandOf(const Craft& h) { const Profile* p = h.pf ? h.pf : h.hp; if (p->band[1] > p->band[0]) return {p->band[0], p->band[1]}; return h.kind == HELI ? Band{80, 370} : h.pf && h.pf->sec == "Airliner" ? Band{140, 540} : Band{86, 255}; }
static double subOf(const Band& b, const V& loc, const V& u, double sea) { return clampd((sea - (loc.z + u.z * (b.z0 + b.z1) / 2)) / (b.z1 - b.z0) + 0.5, 0, 1); }
// air18 (the user: it only got slowly deeper): it floats high for a moment, fills, is awash at `secs` and then has a fifth of its weight in buoyancy left: about 4 m/s down
static double floodVol(double m, double t, double secs) { const double x = t / (std::max)(secs, 1.0); return m / 1000 * (x < 0.4 ? 2.2 : x < 1 ? 2.2 - 2 * (x - 0.4) : (std::max)(0.2, 1 - 1.6 * (x - 1))); }
static double lowTip(const V& c, const V& axis, double R) { return c.z - R * sqrt((std::max)(0.0, 1 - axis.z * axis.z)); }   // the lowest point of a turning disc
struct WaterOut { V dv, dw; };
static WaterOut waterForces(double vol, double m, double sub, const V& vel, const V& f, const V& u, const V& om, double dt, double hull = 1 /* share of the drag along the hull: a float slides */, double damp = 1 /* flooded: it slips under faster */) {
    WaterOut w;
    if (sub <= 0) return w;
    const double sp = len(vel), quad = 6e-4 * sp;                                    // linear drag (FloatDrag along, FloatDamp up and down) and 0.06 v^2 (m/s), at most 6 g
    w.dv = V{vel.x * (kFloatDrag + quad), vel.y * (kFloatDrag + quad), vel.z * (kFloatDamp * damp + quad)} * -(sub * dt);
    const double a = len(w.dv), lim = (std::min)(6 * G * dt, sp); if (a > lim) w.dv = w.dv * (lim / a);
    w.dv = w.dv + f * (-dot(w.dv, f) * (1 - hull));
    w.dv.z += G * 1000 * vol * sub / m * dt;                                          // Archimedes against the whole weight: too little volume and it goes down
    w.dw = om * -(std::min)(2.5 * sub * dt, 1.0);
    if (1000 * vol >= m) w.dw = w.dw + cross(u, V{0, 0, 1}) * (std::min)(1.5 * sub * dt, 1.0);     // afloat it rights itself
    return w;
}
// Engines and discs in the water. Every propeller for itself: a blade tip 10 cm under and that engine is dead, the others go on; it
// comes back 3 s after it is dry. All of them (or the helicopter's main rotor) = the engine is off and stays off until it is out
// of the water and started again.
static void wetEngines(Craft& h, double dt) {
    static uintptr_t fCL = api->find_object("Function", "K2_GetComponentLocation", "SceneComponent");
    const V f = vec(h.v.o, fFwd), r = vec(h.v.o, fRight), u = vec(h.v.o, fUp), loc = vec(h.v.o, fLoc);
    const double sea = seaAt(loc);
    h.sub = subOf(bandOf(h), loc, u, sea);
    int n = 0, dead = 0; double live = 0, side = 0;
    for (auto& p : h.parts) {
        if ((p.role != R_MAIN && p.role != R_TAIL && p.role != R_PROP) || !alive(p.c) || !fCL) continue;
        const V c = vec(p.c.o, fCL);
        if (lowTip(c, p.role == R_MAIN ? u : p.role == R_TAIL ? r : f, (std::max)(p.radius, 60.0)) < sea - 10) {
            if (!p.wet) MT_LOG("aircraft %s: %s in the water -- it stops", objName(classOf(h.v.o)).c_str(), objName(p.c.o).c_str());
            p.wet = true; p.dryAt = now_s + 3;
        } else if (p.wet && now_s > p.dryAt) p.wet = false;
        p.run = p.wet ? (std::max)(0.0, p.run - dt / 0.5) : (std::min)(1.0, p.run + dt / 3);
        if (p.role == R_TAIL) continue;
        n++; dead += p.wet; live += p.run; side += p.run * (dot(c - loc, r) > 50 ? 1 : dot(c - loc, r) < -50 ? -1 : 0);
    }
    h.live = n ? live / n : h.sub > 0.6 ? 0 : 1; h.asym = n ? side / n : 0;
    const bool wet = n ? dead == n : h.sub > 0.6;
    if (wet && !h.flooded) MT_LOG("aircraft %s: engine under water, off", objName(classOf(h.v.o)).c_str());
    if (!wet && h.flooded) MT_LOG("aircraft %s: out of the water, it can be started again", objName(classOf(h.v.o)).c_str());
    h.flooded = wet;
    if (wet && oIgn >= 0 && oEngComp >= 0) {     // the game's engine too: ignition off as long as it is under
        uintptr_t e = get<uintptr_t>(h.v.o + oEngComp); uint8_t z = 0;
        if (aliveObj(e) && get<uint8_t>(e + oIgn) != 0) wr(e + oIgn, &z, 1);
    }
}

// air4 (the user: "how do I reverse?" -- the gearbox is always neutral): on the wheels, with the throttle / collective at zero
// and the engine running, holding Ctrl further pushes the aircraft back at up to ReverseKmh (prop / rotor reverse pitch).
// Never in the air. Returns the velocity change to add this frame (cm/s), along the body's -forward on the ground plane.
static double kRevKmh = 8, kRevAccel = 150;
static V reverseDv(Craft& h, V vel, V f, double dt) {
    const V fh = unit(V{f.x, f.y, 0});
    const double vf = dot(vel, fh), want = -kRevKmh / 0.036;
    if (!h.reversing) { h.reversing = true; MT_LOG("aircraft %s: reverse (Ctrl at idle, up to %.0f km/h)", objName(classOf(h.v.o)).c_str(), kRevKmh); }
    return fh * clampd(want - vf, -kRevAccel * dt, kRevAccel * dt);
}

// ---- air9: rotors and propellers against the world ----
// None of them may carry a colliding physics body: welded to the vehicle, a spinning blade that touches anything is an
// impulse on the airframe that throws it. So: standing still, a disc's component blocks only pawns (solid to a person; needs
// the blade hulls of PLUGIN_NEEDS_26.md); turning, it has no collision and four rays along the blades look for obstacles --
// a hit costs rotor / engine speed, never a push. A person on foot in a turning disc is shoved clear.
static bool kBladeStrike = true;
static void discs(Craft& h, bool simulated) {
    if (now_s < h.nextDisc) return;
    h.nextDisc = now_s + 0.1;
    static uintptr_t fEn = api->find_object("Function", "SetCollisionEnabled", "PrimitiveComponent"), fAll = api->find_object("Function", "SetCollisionResponseToAllChannels", "PrimitiveComponent"),
                     fCh = api->find_object("Function", "SetCollisionResponseToChannel", "PrimitiveComponent"), fB = api->find_object("Function", "GetLocalBounds", "StaticMeshComponent"),
                     fCL = api->find_object("Function", "K2_GetComponentLocation", "SceneComponent"), fLaunch = api->find_object("Function", "LaunchCharacter", "Character"),
                     cChar = api->find_object("Class", "Character", "/Script/Engine");
    static const int pMin = fB ? off(fB, "Min") : -1, pMax = fB ? off(fB, "Max") : -1;
    if (!fEn || !fAll || !fCh || !fCL || pMin < 0 || pMax < 0) return;
    const double n = h.kind == HELI ? h.spool : h.eng;
    const V f = vec(h.v.o, fFwd), r = vec(h.v.o, fRight), u = vec(h.v.o, fUp);
    bool hit = false;
    for (auto& p : h.parts) {
        if ((p.role != R_MAIN && p.role != R_TAIL && p.role != R_PROP) || !alive(p.c)) continue;
        if (p.radius <= 0) {
            unsigned char q[0x40] = {0}; api->process_event(p.c.o, fB, q);
            double a[3], b[3]; memcpy(a, q + pMin, 24); memcpy(b, q + pMax, 24);
            for (int k = 0; k < 3; k++) p.radius = (std::max)(p.radius, (std::max)(fabs(a[k]), fabs(b[k])));
            if (p.radius < 10 || p.radius > 2000) p.radius = 10;
        }
        const int solid = n < 0.05 ? 1 : 0;
        if (p.solid != solid) {
            p.solid = solid;
            unsigned char q[0x10] = {0}; api->process_event(p.c.o, fAll, q);                    // ECR_Ignore
            q[0] = 2; q[1] = 2; api->process_event(p.c.o, fCh, q);                              // ECC_Pawn -> ECR_Block
            q[0] = (unsigned char)solid; q[1] = 0; api->process_event(p.c.o, fEn, q);           // QueryOnly / NoCollision
        }
        if (n < 0.2) continue;
        const V c = vec(p.c.o, fCL), axis = p.role == R_MAIN ? u : p.role == R_TAIL ? r : f, a = p.role == R_PROP ? r : f, b = cross(axis, a);
        const double turn = (p.role == R_MAIN ? h.rotorA : p.role == R_TAIL ? h.tailA : p.ang) * D2R;
        if (kBladeStrike && simulated) for (int k = 0; k < 4 && !hit; k++) {
            const double t = turn + k * 1.5707963;
            hit = rayHits(h.v.o, c, c + (a * cos(t) + b * sin(t)) * (p.radius * 0.95));
        }
        const uintptr_t me = playerPawn();
        if (me && fLaunch && cChar && api->is_a(classOf(me), cChar)) {   // this machine's player, on foot
            const V d = vec(me, fLoc) - c; const double along = dot(d, axis); const V in = d - axis * along;
            if (fabs(along) < 90 && len(in) < p.radius + 30) {
                V away = unit(V{d.x, d.y, 0}) * 700 + V{0, 0, 250};
                static const int pL = off(fLaunch, "LaunchVelocity"), pX = off(fLaunch, "bXYOverride"), pZ = off(fLaunch, "bZOverride");
                if (pL >= 0 && pX >= 0 && pZ >= 0) { unsigned char q[0x40] = {0}; memcpy(q + pL, &away, 24); q[pX] = q[pZ] = 1; api->process_event(me, fLaunch, q); }
            }
        }
    }
    if (hit && now_s - h.strikeAt > 0.5) {
        h.strikeAt = now_s;
        if (h.kind == HELI) h.spool *= 0.75; else h.eng *= 0.7;
        if (now_s - h.strikeSaid > 5) { h.strikeSaid = now_s; MT_LOG("aircraft %s: BLADE STRIKE, rotor / propeller at %.0f%%", objName(classOf(h.v.o)).c_str(), (h.kind == HELI ? h.spool : h.eng) * 100); }
    }
}

// ---- helicopter, one game frame ----
// air2 (the user's scheme): Shift / Ctrl = collective, how much rotor force pushes down (lift along the rotor mast = the body's
// up, so it always lifts the way the airframe is tilted); W/S/A/D = cyclic, the body pitches / rolls at CyclicRate with no
// attitude limit (loops, rolls, flips); Z / C = tail rotor yaw. Keys released: a gentle assist (StabAssist) levels it and
// (VzAssist) damps the climb / sink; 0 turns either off.
// air5 (the user: W pitched the nose down far too fast): the commanded body rates are a lag (CyclicLag s) toward a target
// whose size scales with the rotor's authority -- rotor speed^2 x (0.35 + 0.65 x collective share of hover) -- so a heli on
// a slow rotor or a low collective answers sluggishly and a fully driven one turns at CyclicRate2 deg/s at most.
static double kCycRate = 32, kCycLag = 0.8, kYawRate = 30, kYawLag = 0.6, kLevelRate = 12, kStab = 0.8, kVzAssist = 0.6;
static double autoSpool(double vz) { return clampd(-vz / 1333.0, 0, 0.95); }   // rotor speed the descent (cm/s) sustains
// air10: the lift and the body rates on their own, so the offline sling simulation flies exactly what the game flies.
struct HeliIn { double dt = 0, coll = 0, spool = 1, aMax = 0; V vel, va, f, r, u, om; int fwd = 0, right = 0, yaw = 0; double tail = 1 /* the tail rotor's share */; bool assist = true, engOn = true; V pull; double calm = 1 /* share of the self-levelling and the height hold a storm (or N) leaves */, brake = 1 /* of the drift */; double heavy = 0 /* share of its weight that is load */; };   // pull: what a sling load does to it, cm/s^2
// air18: the lever's HOVER mark hovers a loaded machine too, out of the same reserve
static double loadedLift(double coll, double aMax, double heavy) { const double l = coll * aMax; return heavy > 0 ? (std::min)(l + G * heavy * (std::min)(coll * kLiftMax, 1.0), (std::max)(l, aMax)) : l; }
static double heliLift(const HeliIn& I) {
    double lift = loadedLift(I.coll, I.aMax, I.heavy);
    if (I.assist) lift = clampd(lift - kVzAssist * I.calm * I.vel.z * (std::max)(I.u.z, 0.2), 0, I.aMax * 1.15);
    // a load on the hook is carried on top, out of the same reserve: the HOVER mark stays the hover, the climb gets weaker
    if (I.pull.z < 0) lift = (std::min)(lift - I.pull.z / (std::max)(I.u.z, 0.5), (std::max)(lift, I.aMax));
    if (!I.engOn && I.vel.z > 0) lift = (std::min)(lift, 0.98 * G);   // no climbing without the engine
    return lift;
}
// air17: with the pilot out of his seat it hovers over one spot (a winch needs that); flown by hand it drifts with the wind
static V heliAir(V vel, V wind, bool left) { return left ? vel : vel - wind; }
static V heliDrag(const HeliIn& I) {   // the air's share of the velocity change this frame
    const V vh{I.va.x, I.va.y, 0};   // drag on the air, so the wind carries it
    const double sp = len(vh);
    const bool cyc = I.fwd || I.right;
    double k = (kDragLin + kDragQuad * sp + (cyc ? 0 : kHoverBrake * I.brake * (I.engOn ? 1.0 : 0.15) * (std::max)(I.u.z, 0.0))) * I.dt;
    V dv = vh * -(std::min)(k, 1.0);
    const double hdg = atan2(I.f.y, I.f.x);
    const V rh{-sin(hdg), cos(hdg), 0};
    return dv - rh * (dot(I.va, rh) * (std::min)(kSideDamp * I.dt, 1.0));
}
static V heliTurn(const HeliIn& I, V& rc) {   // the angular velocity change this frame; rc = the lagged commanded rates, deg/s
    const V &f = I.f, &r = I.r, &u = I.u, &om = I.om; const double dt = I.dt; const bool cyc = I.fwd || I.right;
    // body rates: roll right = -forward, pitch up = -right, yaw right = +up (the plane's mapping, selfTest 3..5)
    const double hov = 1.0 / (std::max)(kLiftMax, 0.1);
    const double auth = clampd(I.spool * I.spool * (0.35 + 0.65 * clampd(I.coll / hov, 0, 1.2)), 0, 1.2);
    double tp = I.right * kCycRate * auth, tq = -I.fwd * kCycRate * auth;
    const double ty = I.yaw * kYawRate * (0.3 + 0.7 * I.spool) * I.tail + (1 - I.tail) * 40 * I.coll * I.spool;   // without its tail rotor the main rotor turns it
    if (!cyc && kStab > 0) {   // released: drift back toward level (pitch and roll), slow and never a clamp
        V lvl = cross(u, V{0, 0, 1}) * (kAttGain * kStab * I.calm);
        tp = clampd(-dot(lvl, f) / D2R, -kLevelRate, kLevelRate) * auth;
        tq = clampd(-dot(lvl, r) / D2R, -kLevelRate, kLevelRate) * auth;
    } else if (!cyc) { tp = -dot(om, f) / D2R; tq = -dot(om, r) / D2R; }   // no assist: keep turning as it was
    rc.x += (tp - rc.x) * (std::min)(dt / kCycLag, 1.0);
    rc.y += (tq - rc.y) * (std::min)(dt / kCycLag, 1.0);
    rc.z += (ty - rc.z) * (std::min)(dt / kYawLag, 1.0);
    V want = f * (-rc.x * D2R) + r * (-rc.y * D2R) + u * (rc.z * D2R);
    return (want - om) * (std::min)(kRateGain * dt, 1.0);
}
// air10: a sling load. The rope pulls at the winch, 2 m beside and 3 m above the mass centre, which rolled and pitched the
// helicopter over. What the rope does is measured (how the body moved since the last frame, minus what we did to it) and its
// turning part is countered, up to what a rotor head can give: the pull then acts as if it hung at the mass centre.
static double kSlingHold = 0.92, kSlingMax = 10.0 /* rad/s^2 */, kSlingDamp = 0.5 /* 1/s, the load's swing against the helicopter */;
struct Sling { V om0, dw0, v0, dv0, tq, pull; bool on = false; };
static V slingObserve(Sling& s, V vel, V om, double dt) {   // returns the turn to add; s.pull is the load's acceleration on us
    if (s.on) {
        const double k = 1 - exp(-dt / 0.12);
        s.tq = s.tq + ((om - s.om0 - s.dw0) * (1 / dt) - s.tq) * k;
        s.pull = s.pull + ((vel - s.v0 - s.dv0) * (1 / dt) + V{0, 0, G} - s.pull) * k;
        if (!finite3(s.tq) || !finite3(s.pull)) s = Sling{};
    }
    s.on = true;
    const double l = len(s.tq);
    return s.tq * (-kSlingHold * dt * (l > kSlingMax ? kSlingMax / l : 1));
}
// air18: cargo that lies loose in a hold presses on the floor and turns the airframe, and no mass the game reports says so. The same observation, its small change left alone
struct Feel { V turn, pull; };
static Feel loadFeel(Sling& s, V vel, V om, double dt, double most /* rad/s^2 it may counter */) {
    if (dt > 0.05) s.on = false;                       // a hitch: what happened in it is not a load
    V t = slingObserve(s, vel, om, dt); const double l = len(s.tq), g = len(s.pull) / G;
    return {t * (smooth01((l - 0.1) / 0.2) * (std::min)(1.0, most / (std::max)(l, 1e-6))), s.pull * (smooth01((g - 0.02) / 0.04) * (std::min)(1.0, 1.5 / (std::max)(g, 1e-6)))};
}
static std::unordered_map<uintptr_t, Sling> feels;
static uintptr_t slungLoad(Craft& h) {   // the vehicle or cargo on one of our winches, 0 = none
    static uintptr_t cW = api->find_object("Class", "MTWinchComponent", "/Script/MotorTown"), fBy = api->find_object("Function", "K2_GetComponentsByClass", "Actor");
    static const int oA = cW ? off(cW, "Net_bAttached") : -1, oB = cW ? off(cW, "Net_AttachedActor") : -1, pC = fBy ? off(fBy, "ComponentClass") : -1, pR = fBy ? off(fBy, "ReturnValue") : -1;
    if (oA < 0 || oB < 0 || pC < 0 || pR < 0) return 0;
    if (now_s > h.nextWinch) {
        h.nextWinch = now_s + 2; h.winches.clear();
        alignas(16) unsigned char q[0x40] = {0}; memcpy(q + pC, &cW, 8);
        api->process_event(h.v.o, fBy, q);
        uintptr_t d = 0; int n = 0; memcpy(&d, q + pR, 8); memcpy(&n, q + pR + 8, 4);
        for (int i = 0; d && i < n && i < 16; i++) h.winches.push_back(refOf(get<uintptr_t>(d + 8ull * i)));
    }
    for (auto& w : h.winches) if (alive(w) && get<uint8_t>(w.o + oA)) { uintptr_t b = get<uintptr_t>(w.o + oB); if (b != h.v.o && aliveObj(b)) return b; }
    return 0;
}
// standing: lift under the weight, wheels (or floats) within 60 cm of the ground, no bounce, and no way on (a ship's deck may carry it along). In the air: the ground is over 1.5 m away.
static bool settling(double liftUp, double agl, bool floating, double vz, double gs) { return liftUp < G * 0.98 && (agl < 60 || floating) && fabs(vz) < 120 && gs < 1200; }
static bool offGround(double agl, bool floating, double vz) { return agl > 150 && !floating && fabs(vz) > 150; }   // moving: a stand the ray cannot see is still a stand
static void flyHeli(Craft& h, double dt, uintptr_t root, V loc, V vel, V f, V r, V u, double m, bool keys, bool anyDriver, double agl, const WaterOut& wo) {
    uintptr_t v = h.v.o;
    const bool cUp = keys && held(VK_SHIFT), cDn = keys && held(VK_CONTROL);
    const bool fwd = keys && held('W'), back = keys && held('S'), left = keys && held('A'), right = keys && held('D');
    const bool yl = keys && held(kYawL), yr_ = keys && held(kYawR);
    if (cUp) h.coll = (std::min)(1.0, h.coll + kCollRate * dt);
    if (cDn) h.coll = (std::max)(0.0, h.coll - kCollRate * dt);
    V wind = windAt(loc, now_s);
    const V dvB = wo.dv;
    const bool engOn = engineOn(h);
    // air9: engine off = no power, but the rotor keeps its lift while it turns, and the air of the descent keeps it turning
    // (autorotation: ~10 m/s down with the collective up; sinking faster stores rotor speed for a flare)
    const double aMax = kLiftMax * G * h.spool * h.spool * h.m0 / m * liftShare(h.share), heavy = clampd(1 - h.m0 / m, 0, 0.6);
    if (h.left) h.coll += clampd((std::min)(G / (std::max)(aMax + G * heavy * kLiftMax, 1.0), 1.0) - h.coll, -0.3 * dt, 0.3 * dt);   // the pilot left the seat: it hovers
    else if (!anyDriver) h.coll = (std::max)(0.0, h.coll - 0.1 * dt);   // nobody at the controls: it settles down
    h.autoro = engOn || h.landed ? 0 : autoSpool(vel.z);
    double lift = loadedLift(h.coll, aMax, heavy);
    if (h.landed && offGround(agl, h.floating, vel.z)) { h.landed = false; h.calmSince = 0; MT_LOG("helicopter %s: in the air, %.0f m up -- it flies", objName(classOf(v)).c_str(), agl / 100); }   // dropped, lifted, or its ground went away
    if (h.landed) {
        { const double k = (std::min)(4 * dt, 1.0); h.defl[0] += ((right ? 1 : 0) - (left ? 1 : 0) - h.defl[0]) * k; h.defl[1] += ((fwd ? 1 : 0) - (back ? 1 : 0) - h.defl[1]) * k; h.defl[2] += ((yr_ ? 1 : 0) - (yl ? 1 : 0) - h.defl[2]) * k; }   // the controls move on the ground too
        if (lift * (std::max)(u.z, 0.0) > G * 1.02 && h.spool > 0.85 && engOn) { h.landed = false; h.calmSince = 0; MT_LOG("helicopter %s: take-off (collective %.2f, rotor %.2f, %.0f kg)%s", objName(classOf(v)).c_str(), h.coll, h.spool, m, h.floating ? " from the water" : ""); }
        else {
            if (cUp && now_s - h.lastLog > 2) { h.lastLog = now_s; MT_LOG("helicopter: collective %.2f, rotor at %.0f%%%s", h.coll, h.spool * 100, h.spool < 0.5 ? " -- start the engine (E)" : ""); }
            const bool rev = cDn && h.coll <= 0.001 && h.spool > 0.5 && !h.floating && agl < 80;
            if (rev) push(root, reverseDv(h, vel, f, dt), V{});
            else h.reversing = false;
            if (h.sub > 0) push(root, wo.dv, wo.dw);
            return;
        }
    }
    h.reversing = false;
    // landed: a second of standing still
    if (settling(lift * (std::max)(u.z, 0.0), agl, h.floating, vel.z, hypot(vel.x, vel.y))) {
        if (h.calmSince == 0) h.calmSince = now_s;
        if (now_s - h.calmSince > 1.0) { h.landed = true; MT_LOG("helicopter %s: landed%s", objName(classOf(v)).c_str(), h.floating ? " on the water" : ""); return; }
    } else h.calmSince = 0;
    HeliIn I; I.dt = dt; I.coll = h.coll; I.spool = h.spool; I.aMax = aMax; I.heavy = heavy; I.vel = vel; I.va = heliAir(vel, wind, h.left); I.f = f; I.r = r; I.u = u; I.om = angVel(root);
    I.fwd = (fwd ? 1 : 0) - (back ? 1 : 0); I.right = (right ? 1 : 0) - (left ? 1 : 0); I.yaw = (yr_ ? 1 : 0) - (yl ? 1 : 0);
    I.assist = !cUp && !cDn && kVzAssist > 0 && (anyDriver || h.left); I.engOn = engOn;
    bool storm = false; const V ups = upsetAt(loc, storm); I.calm = calmShare(ups) * (storm ? 1 - 0.8 * smooth01(fabs(wind.z) / 800) : 1);
    if (!kSelfLevel && !h.left) I.calm = 0, I.brake = 0.15;   // it keeps the attitude, the climb and the drift it has
    for (auto& p : h.parts) if (p.role == R_TAIL) I.tail = p.run;
    if (!finite3(I.om)) return;
    static std::unordered_map<uintptr_t, Sling> slings;
    const uintptr_t load = slungLoad(h); V turn{};
    if ((load != 0) != h.slung) {
        h.slung = load != 0;
        double lm = 0;
        if (load) { uintptr_t lr = 0; api->process_event(load, fRoot, &lr); if (aliveObj(lr) && api->is_a(classOf(lr), cPrim)) { unsigned char q[0x20] = {0}; api->process_event(lr, fMass, q); float x; memcpy(&x, q + pMassRet, 4); lm = x; } }
        MT_LOG("helicopter %s: %s%s, %.0f kg on %.0f kg", objName(classOf(v)).c_str(), load ? "sling load " : "load released", load ? objName(classOf(load)).c_str() : "", lm, m);
    }
    if (!load) slings.erase(v); else { turn = slingObserve(slings[v], vel, I.om, dt); I.pull = slings[v].pull; }
    const bool loose = !load && agl > 150 && h.sub <= 0;
    if (loose) { const Feel F = loadFeel(feels[v], vel, I.om, dt, kSlingMax); turn = F.turn; I.pull = F.pull; } else feels.erase(v);
    lift = heliLift(I);
    if (h.floating) lift = (std::max)(0.0, lift - dvB.z / (std::max)(dt, 1e-4));   // the water carries part of it
    // a storm's draft carries it up or down with the air, its rolls and kicks turn it
    const V draft = storm ? V{0, 0, (wind.z - vel.z) * (std::min)(0.9 * dt, 1.0) * (std::min)(fabs(wind.z) / 300, 1.0)} : V{};
    const V dv = u * (lift * dt) + dvB + heliDrag(I) + draft, dw = heliTurn(I, h.rc) * (1 - h.sub) + turn + wo.dw + (f * -ups.x + r * -ups.y + u * ups.z) * (D2R * (std::min)(kRateGain * dt, 1.0));
    push(root, dv, dw);
    if (loose) { Sling& s = feels[v]; s.om0 = I.om; s.dw0 = dw; s.v0 = vel; s.dv0 = dv; }
    if (load) {
        Sling& s = slings[v]; s.om0 = I.om; s.dw0 = dw; s.v0 = vel; s.dv0 = dv;
        if (api->is_a(classOf(load), cVeh) && simulatesHere(load)) {   // the game's rope has next to no damping: ease the load's swing against us
            uintptr_t lr = 0; api->process_event(load, fRoot, &lr);
            unsigned char q[0x20] = {0};
            if (aliveObj(lr) && api->is_a(classOf(lr), cPrim)) { api->process_event(lr, fIsSim, q); if (q[oSimRet]) push(lr, (vel - vec(load, fVel)) * (std::min)(kSlingDamp * dt, 1.0), V{}); }
        }
    }
    h.defl[0] = h.rc.x / kCycRate; h.defl[1] = -h.rc.y / kCycRate; h.defl[2] = h.rc.z / (std::max)(kYawRate, 1.0);
    if (now_s - h.lastLog > 2) {
        h.lastLog = now_s;
        MT_LOG("helicopter %s: z %.0f, vz %.0f, %.0f km/h, collective %.2f, lift %.2f g of %.2f, rotor %.2f, up.z %.2f, %.0f kg, wind %.1f m/s%s%s%s",
               objName(classOf(v)).c_str(), loc.z, vel.z, len(V{I.va.x, I.va.y, 0}) * 0.036, h.coll, lift / G, aMax / G, h.spool, u.z, m, len(wind) / 100,
               anyDriver ? "" : ", no driver", load ? ", load on the hook" : "", h.floating ? ", on the water" : "");
    }
}

// ---- plane, one game frame ----
// air9: the flight model on its own, so the offline simulation (selfTest) flies exactly what the game flies.
// air12 (27 Dec, the user: "why airplane can't 180? I wanna be able to fly it in all possible ways"): no attitude limits and no
// levelling. Everything is in the body's own axes, the stick commands RATES (S loops it, A/D roll it), the wing stops flying at
// the stall angle on either side and is a flat plate beyond it, and hands off it keeps the path it is on, any way up.
struct PlaneIn { V va /* velocity through the air */, vel, f, r, u; double boost = 1 /* a stronger engine than the factory's */; double elev = 0, ail = 0, rud = 0, flap = 0, power = 0 /* thrust share, 0 = engine off */, asym = 0 /* right engines' share minus the left's */, gear = 1, t = 0, gameK = 0, sub = 0 /* share under water */, calm = 1 /* share of the hands-off levelling that is left */, load = 1 /* mass now over empty mass */; bool manual = false /* self-levelling switched off */; bool onGround = false; V pull; /* what a loose load does to it, cm/s^2 */ };
struct PlaneOut { double ias = 0, aoa = 0, slip = 0, gload = 1, lift = 0, drag = 0, thrust = 0, bank = 0, pitch = 0, auth = 0, pr = 0, rr = 0, yr = 0, resp = 1; bool stall = false; V acc; };
static double bankOf(const V& r, const V& u) { return atan2(-r.z, u.z) / D2R; }        // right wing down = +
static double pitchOf(const V& f) { return asin(clampd(f.z, -1, 1)) / D2R; }           // nose up = +
// air19: how heavy a load feels to the wing and the propellers. At its true weight a freighter with 8 t aboard needed 1,226 m of a 1,100 m runway; so: off after ~590 m with 8 t, ~750 m with 16 t
// (dc_work/aircraft/takeoff_sim.py). The controls still get the true weight (stick)
static double wingLoad(double load) { return pow(load, 0.35); }
static PlaneOut planeCore(const Profile& P, const PlaneIn& I) {
    PlaneOut o;
    const V &va = I.va, &f = I.f, &r = I.r, &u = I.u;
    const double spd = len(va), vs = P.vs * (1 - 0.24 * I.flap) * sqrt((std::max)(I.load, 1.0)) / 3.6 * 100;   // cm/s; flaps lower the stall 12 % / 24 % (that is 1.3x / 1.7x the lift at a speed), a load raises it
    const double dry = 1 - smooth01((I.sub - P.wet0) / 0.3), q = (spd / vs) * (spd / vs) * dry;   // dynamic pressure in units of the stall speed's; none for a wing under water
    // angles: AoA in the body's vertical plane, the whole circle (+-180 = sliding backwards), sideslip sideways (+ = air from the right)
    const double vf = dot(va, f), vu = dot(va, u), vr = dot(va, r);
    const double aoa = spd > 100 ? atan2(-vu, vf) / D2R : 0;
    const double slip = spd > 100 ? atan2(vr, (std::max)(sqrt(vf * vf + vu * vu), 1.0)) / D2R : 0;
    const double over = fabs(aoa) - P.aStall, span = P.aStall + P.a0;
    const double cnLo = (P.a0 - P.aStall) / span;                                     // upside down the wing gives this much (the Skylark -0.58)
    const double cn = clampd((aoa + P.a0) / span, cnLo, 1.0) * (1 - P.stallDrop * smooth01(over / 8)), plate = smooth01((over - 8) / 20);
    o.stall = over > 0 && spd > 0.3 * vs && dry > 0.5;
    // forces (accelerations, cm/s^2)
    const V vdir = spd > 1 ? va * (1 / spd) : f;
    const V liftDir = unit(cross(vdir, r));              // perpendicular to the airflow, the body's up side in forward flight
    o.lift = G * q * cn * (1 - plate);
    o.drag = G * q * ((P.cd0 + 0.03 * I.flap + 0.05 * I.flap * I.flap + P.gearDrag * I.gear) + P.kind * cn * cn * (1 - plate));
    o.thrust = I.power * I.boost * P.tw * G / (std::max)(I.load, 1.0) * (std::max)(0.0, 1.0 - (std::max)(vf, 0.0) / (P.vprop / 3.6 * 100));
    V acc = liftDir * o.lift + u * (G * q * plate * 1.1 * sin(aoa * D2R)) - vdir * (o.drag - I.gameK * spd * spd / 100 * dry) + f * o.thrust;
    const V perp = acc + V{0, 0, -G} + I.pull; const double heavy = clampd(1 - I.pull.z / G, 0.5, 2.5);                    // what bends the path (the side force is left out: it answers the slip)
    if (!I.onGround) acc = acc - r * (vr * P.sideK * (std::min)(1.0, spd / (1.3 * vs)) * dry);   // the fuselage resists slip (on the ground the tyres do)
    o.acc = acc;
    // rates (body): p roll right, q pitch up, r yaw right. The surfaces work in the airflow and in the propeller's wash
    const double qa = q + 0.3 * I.power, auth = clampd(q, 0, 1.6), A = clampd(qa, 0.25, 1.0);
    o.auth = auth; o.bank = bankOf(r, u); o.pitch = pitchOf(f);
    o.resp = smooth01(sqrt(q) / 0.3 + 0.6 * I.power * dry);   // no airflow, no wash: nothing turns it, it keeps the rotation it has
    if (I.onGround) o.pr = I.elev * (std::min)(P.pitchRate, 20.0) * clampd(auth, 0.2, 1.0);
    else {
        const double slow = (std::max)(spd, 1500.0), el = I.elev, w = 1 - clampd(fabs(el) * 2.5, 0, 1);   // w = how far the stick is released
        const double hold = dot(perp, liftDir) / slow / D2R;       // the pitch rate at which the nose follows the curving path
        const double z = liftDir.z, upright = clampd(z, 0, 1);
        // stick: a rate, kept inside what the wing can do -- a little past the stall (it mushes and drops), 4.5 g up, 2.5 g down
        const double hiA = (std::min)(P.aStall + 2.5, 4.5 / (std::max)(q, 0.05) * span - P.a0), loA = (std::max)(-P.aStall - 1.5, -2.5 / (std::max)(q, 0.05) * span - P.a0);
        const double stick = clampd(el * P.pitchRate * A, hold + 2.5 * P.trimK * (loA - aoa), hold + 2.5 * P.trimK * (hiA - aoa));
        // hands off: the angle of attack that keeps the path straight whatever way up it is (inverted: negative; on its side: none);
        // upright a path near level eases to level; slow and without power it glides instead of holding on into a stall
        const double path = asin(clampd(vdir.z, -1, 1)) / D2R, need = heavy * (1 - vdir.z * vdir.z) * z / (std::max)(z * z, 0.12) / (std::max)(q, 0.05);
        const double glide = smooth01((1.35 - spd / vs) / 0.15) * (1 - clampd(I.power / 0.5, 0, 1)) * upright;
        const double level = (std::max)(glide, 1 - 0.7 * smooth01((fabs(path) - 6) / 6)) * smooth01((z - 0.5) / 0.3);   // steeper it comes round slowly, as a trimmed aeroplane does; upside down or on its side not at all
        const double trim = I.manual ? (std::min)(1.0, heavy / (std::max)(q, 0.05)) : clampd(need, -1, 1);   // switched off: trimmed for 1 g at this speed and no more -- in a bank or upside down the nose falls
        const double want = clampd(trim * span - P.a0 + clampd(P.pathK * (-glide * spd / 8 / slow / D2R - path), -5, 5) * (I.manual ? 0 : level) * I.calm, -P.aStall + 3, P.aStall - 3);
        o.pr = (1 - w) * stick + w * (hold + P.trimK * (want - aoa) * clampd(A, 0.3, 1.0));
        if (o.stall) o.pr -= (aoa > 0 ? 1 : -1) * P.stallDrop * 25 * smooth01(over / 4);
        // far past the stall it is an arrow: the nose swings back into the airflow (out of a tail slide it flops over)
        if (plate > 0) o.pr += plate * (-90 * sin(aoa * D2R) * clampd(q, 0, 1) + (cos(aoa * D2R) < -0.9 ? 8 : 0) - o.pr + el * P.pitchRate * 0.4 * A);
        // A/D roll it, on and on; released the roll stops where it is (within a few degrees of level it settles level)
        o.rr = I.ail * P.rollRate * A;
        if (fabs(I.ail) < 0.02 && u.z > 0 && fabs(o.pitch) < 30) o.rr = -o.bank * P.levelK * (I.manual ? 0 : I.calm) * (1 - smooth01((fabs(o.bank) - 5) / 5));
        if (o.stall) o.rr += 5 * sin(I.t * 7.3) * (1 - plate);              // buffet
        // weathervane: air moving to the right of the nose (slip > 0) swings the nose right into it (25 Dec in game: with the
        // sign the other way round it diverged) + the path's own curve sideways (a banked turn) + rudder + engines out on one side
        o.yr = clampd(P.yawK * slip, -60, 60) * clampd(q, 0, 1) + clampd(dot(perp, r) / slow / D2R, -40, 40) + I.rud * (P.inertia > 0 ? 0.85 : 0.6) * P.pitchRate * clampd(qa, 0.3, 1.0) - I.asym * I.power * 6;
    }
    o.ias = spd; o.aoa = aoa; o.slip = slip; o.gload = dot(acc, u) / G;
    return o;
}
// air18 (the user: "way too snappy"): key -> surfaces (ctlLag) -> what the airframe makes of them (inertia, more with a load). The simulation flies the same lags.
static void stick(const Profile& P, double* defl, double* eff, double ail, double elev, double load, double dt) {
    const double k = 1 - exp(-dt / (std::max)(P.ctlLag, 0.02)), n = 1 - exp(-dt / (std::max)(P.inertia * sqrt(load), 1e-3));
    defl[0] += (ail - defl[0]) * k; defl[1] += (elev - defl[1]) * k;
    for (int i = 0; i < 2; i++) eff[i] += (defl[i] - eff[i]) * n;
}
// on its floats: the water carries it, so S lifts the nose as on a runway (never past RotateMaxDeg) and the rudder steers in the propeller's wash
static bool onFloats(const Profile& P, double sub) { return P.hullDrag < 1 && sub > 0.05; }
static PlaneOut floatCore(const Profile& P, PlaneIn I) {
    I.onGround = true; PlaneOut o = planeCore(P, I);
    if (o.pitch > P.rotMax) o.pr = (std::min)(o.pr, 0.0);
    o.yr = I.rud * (P.inertia > 0 ? 0.85 : 0.6) * P.pitchRate * clampd(o.auth + 0.5 * I.power, 0.15, 1.0); o.resp = (std::max)(o.resp, 0.3);
    return o;
}
static V planeRates(const PlaneOut& o, const V& f, const V& r, const V& u) { return f * (-o.rr * D2R) + r * (-o.pr * D2R) + u * (o.yr * D2R); }
static V planeTurn(const PlaneOut& o, const V& f, const V& r, const V& u, const V& om, double dt) {   // in the air: toward the wanted rates, as far as there is air to do it; a slow damping otherwise
    return (planeRates(o, f, r, u) - om) * (std::min)(kRateGain * o.resp * dt, 1.0) - om * (std::min)(0.3 * (1 - o.resp) * dt, 1.0);
}

// a plane loaded behind its main wheels would sit down on its tail: the tail stand every freighter carries, done as a hold on the nose.
// Returns the change of nose-up turn rate (rad/s) for this frame; 0 while the nose wheel is where it belongs.
static double tailStand(double pitch, double rate, double limit) { return pitch <= limit ? 0 : (std::min)(0.0, -(pitch - limit) * 0.8 * D2R - rate); }
static PlaneOut flyPlane(Craft& h, double dt, uintptr_t root, V loc, V vel, V f, V r, V u, double m, double agl, bool keys, const WaterOut& wo) {
    const Profile& P = *h.pf;
    uintptr_t v = h.v.o;
    const bool onGround = agl < 80 && h.sub <= 0.02;
    if (keys) {
        if (held(VK_SHIFT)) h.thr = (std::min)(1.0, h.thr + P.thrRate * dt);
        if (held(VK_CONTROL)) h.thr = (std::max)(0.0, h.thr - P.thrRate * dt);
        const int step = (pressed(kFlapKey) ? 1 : 0) - (pressed(kFlapUpKey) ? 1 : 0);
        if (step) { h.flapSet = clampd(h.flapSet + 0.5 * step, 0, 1); tip(h.flapSet > 0.75 ? "FLAPS LANDING" : h.flapSet > 0.25 ? "FLAPS TAKE-OFF" : "FLAPS UP"); MT_LOG("%s: flaps %.0f%%", objName(classOf(v)).c_str(), h.flapSet * 100); }
    }
    const double elev = keys ? (held('W') ? -1 : 0) + (held('S') ? 1 : 0) : 0;   // +1 = nose up
    if (h.left) h.thr = (std::max)(h.thr, 0.6);   // the pilot left the seat: power on, wings level
    const bool taxi = onFloats(P, h.sub);   // A/D steer, they do not roll it
    const double ailKey = h.left ? clampd(-bankOf(r, u) / 40, -0.6, 0.6) : keys ? (held('D') ? 1 : 0) - (held('A') ? 1 : 0) : 0;      // +1 = roll right
    const double ail = taxi ? 0 : ailKey, rud = clampd((keys ? (held(kYawR) ? 1 : 0) - (held(kYawL) ? 1 : 0) : 0) + (taxi ? ailKey : 0), -1, 1);  // +1 = yaw right
    const bool engine = engineOn(h);
    const double load = clampd(m / h.m0, 1, 4);
    { stick(P, h.defl, h.eff, ail, elev, load, dt); const double k = 1 - exp(-dt / (std::max)(P.ctlLag, 0.02)), g = (std::min)(4 * dt, 1.0);   // h.defl: aileron, elevator, rudder, nose steer
      h.defl[2] += ((rud != 0 ? rud : onGround ? ail : 0) - h.defl[2]) * k; h.defl[3] += ((onGround ? ail + rud : 0) - h.defl[3]) * g; }
    PlaneIn I;
    I.vel = vel; I.va = vel - windAt(loc, now_s); I.f = f; I.r = r; I.u = u; I.onGround = onGround; I.t = now_s; I.flap = h.flap;
    I.elev = h.eff[1]; I.ail = h.eff[0]; I.rud = h.defl[2]; I.gear = h.hasGear ? gearLegs(h.gearT) : 1.0;
    I.power = engine ? clampd((h.eng - P.idle) / (1 - P.idle), 0, 1) * h.live * (std::min)(h.share, 1.0) : 0; I.boost = (std::max)(h.share, 1.0);   // the engine model's share above idle, of the engines still turning
    I.asym = h.asym; I.sub = h.sub;
    I.gameK = h.dragOff ? 0 : P.gameDragK * (onGround ? 1.0 : P.gameDragAir);     // only if the game's own drag could not be switched off
    bool storm = false; const V ups = onGround ? V{} : upsetAt(loc, storm); I.calm = calmShare(ups); I.manual = !kSelfLevel && !h.left; I.load = wingLoad(load);
    V om = angVel(root);
    if (!finite3(om)) return PlaneOut{};
    const bool loose = agl > 150 && h.sub <= 0; Feel feel;
    if (loose) { feel = loadFeel(feels[v], vel, om, dt, 3); I.pull = feel.pull; } else feels.erase(v);
    PlaneOut o = taxi ? floatCore(P, I) : planeCore(P, I);
    o.rr += ups.x; o.pr += ups.y; o.yr += ups.z;         // the storm's rolls and kicks, on top of what the pilot and the airframe do
    V dv = o.acc * dt + wo.dv;
    if (onGround && keys && held(VK_CONTROL) && h.thr <= 0.001 && engine && !h.floating) dv = dv + reverseDv(h, vel, f, dt);
    else h.reversing = false;
    if (h.brakes && onGround) {   // wheel brakes, ~0.45 g against the ground speed
        V gh{vel.x, vel.y, 0}; double gsp = len(gh);
        if (gsp > 1) dv = dv - gh * ((std::min)(0.45 * G * dt, gsp) / gsp);
    }
    V dw{};
    if (!onGround) dw = planeTurn(o, f, r, u, om, dt) + feel.turn + wo.dw;
    else if (o.auth > 0.5 && elev > 0) {   // rotation on the take-off run: S only
        V ax = r * -1;
        // never past RotateMax on the wheels: the Starliner's tail scraped the runway at 10.7 deg and it fell back (25 Dec)
        double cur = dot(om, ax), tgt = o.pitch < P.rotMax ? o.pr * D2R : (std::min)(o.pr * D2R, 0.0);
        dw = ax * ((tgt - cur) * (std::min)(kRateGain * dt, 1.0));
    }
    if (onGround && ail == 0 && rud == 0 && o.ias > 300) dw = dw - u * (dot(om, u) * (std::min)(3.0 * dt, 1.0));   // keep the take-off run straight (it swung 20 deg into the crates)
    if (onGround && o.ias > P.vs * 0.6 / 0.036) { const V ax = r * -1; dw = dw + ax * tailStand(o.pitch, dot(om + dw, ax), P.rotMax); }
    push(root, dv, dw);
    if (loose) { Sling& s = feels[v]; s.om0 = om; s.dw0 = dw; s.v0 = vel; s.dv0 = dv; }
    if (now_s - h.lastLog > 2) {
        h.lastLog = now_s;
        MT_LOG("plane %s: ias %.0f km/h, alt %.0f m (agl %.1f), vz %.1f m/s, aoa %.1f, slip %.1f, bank %.0f, pitch %.0f, lever %.2f, power %.2f, %.0f rpm of %.0f%s, lift %.2f g, drag %.2f g, thrust %.2f g, gear %.2f, %.0f kg (x%.2f), loose load %.2f g%s%s%s",
               objName(classOf(v)).c_str(), o.ias * 0.036, (loc.z - kSeaZ) / 100, agl / 100, vel.z / 100, o.aoa, o.slip, o.bank, o.pitch, h.thr, I.power, rpmOf(v), idleRpm(h) + (fullRpm(h) - idleRpm(h)) * I.power,
               engine ? "" : " (engine off)", o.lift / G, o.drag / G, o.thrust / G, I.gear, m, load, -I.pull.z / G, o.stall ? ", STALL" : "", h.flooded ? ", engines under water" : h.live < 0.99 ? ", an engine is out" : h.sub > 0 ? ", in the water" : "", h.brakes ? ", brakes" : "");
    }
    return o;
}

namespace cockpit { static void frame(uintptr_t veh, const std::vector<Part>& parts, bool on); }
// air5: the panel's own moving parts, local driver only, from the values the HUD shows. Every part turns about its OWN X axis
// (the dial face's normal: the mesh is built with the needle pointing up, +Z, at zero) on top of its blueprint rotation;
// UE: a positive roll turns clockwise for someone looking along +X, i.e. the pilot looking at the panel, so +1 = clockwise
// = a rising reading (the preview, make_dash2.py, uses the same sense); NeedleSign -1 flips it if the game check says so. The horizon card also slides along
// its Z by pitch (AttCmPerDeg), the throttle lever pitches by the lever (ThrottleLeverDeg).
static double kNeedleSign = 1, kAttCmPerDeg = 0.35, kThrLeverDeg = 40;
static void instruments(Craft& h) {
    static int oRelRot = [] { uintptr_t c = api->find_object("Class", "SceneComponent", "/Script/Engine"); return c ? off(c, "RelativeRotation") : -1; }();
    for (auto& p : h.parts) {
        if (p.role < R_ALT100 || p.role > R_GLOW || !alive(p.c)) continue;
        if (!p.rotBased && oRelRot >= 0) { memcpy(p.baseRot, (void*)(p.c.o + oRelRot), 24); if (oRelLoc >= 0) memcpy(p.base, (void*)(p.c.o + oRelLoc), 24); p.rotBased = true; }
        const double* b = p.baseRot;
        double roll = 0;
        switch (p.role) {
        case R_ALT100: roll = fmod((std::max)(hud.altSea, 0.0), 100.0) / 100.0 * 360; break;
        case R_ALT1000: roll = fmod((std::max)(hud.altSea, 0.0), 1000.0) / 1000.0 * 360; break;
        case R_VSI: roll = -90 + clampd(hud.vs / 10.0, -1, 1) * 170; break;   // zero at 9 o'clock, +-10 m/s
        case R_ATT: roll = -hud.bank; relLoc(p.c, p.base[0], p.base[1], p.base[2] - hud.pitch * kAttCmPerDeg); break;
        case R_HDG: roll = -hud.hdg; break;
        case R_THRLEVER: relRot(p.c, b[0] - (h.kind == PLANE ? h.thr : h.coll) * kThrLeverDeg, b[1], b[2]); continue;
        }
        relRot(p.c, b[0], b[1], b[2] + kNeedleSign * roll);
    }
}
// the engine follows the lever: the game throttle that brings its rpm to what the lever asks, 700 idle .. full (2800, or a
// little under the fitted engine's own limit)
static double governor(double level, double rpm, double full, double idle = 700) { return clampd((idle + (full - idle) * level - rpm) / (120 * (std::max)(1.0, full / 2800)) + 0.15 * level, 0, 1); }
static double fullRpm(uintptr_t v) {
    static uintptr_t cE = api->find_object("Class", "MTEngineComponent", "/Script/MotorTown"), cD = api->find_object("Class", "MHEngineDataAsset", "/Script/MotorTown"),
                     sP = api->find_object("ScriptStruct", "MTEngineProperty", "/Script/MotorTown");
    static const int oD = cE ? off(cE, "EngineData") : -1, oP = cD ? off(cD, "EngineProperty") : -1, oM = sP ? off(sP, "MaxRPM") : -1;
    uintptr_t e = oEngComp >= 0 ? get<uintptr_t>(v + oEngComp) : 0, d = e && oD >= 0 ? get<uintptr_t>(e + oD) : 0;
    const double mx = d && oP >= 0 && oM >= 0 ? get<float>(d + oP + oM) : 0;
    return mx > 1200 && mx < 20000 ? (std::min)(2800.0, 0.95 * mx) : 2800;
}
static double fullRpm(const Craft& h) { const double r = (h.pf ? h.pf : h.hp)->rpmFull; return r > 0 ? r : fullRpm(h.v.o); }
// the marks of the airspeed dial, from the same numbers the aircraft flies by: a plane's stall with the flaps down and up, its level speed at full power (thrust = drag at 1 g,
// planeCore's terms), a quarter over that; a helicopter's level speed leaned over 20 and 30 degrees (heliLift's drag)
static void speedMarks(const Craft& h, double* m) {
    if (h.kind == HELI) {
        auto at = [](double deg) { return (sqrt(kDragLin * kDragLin + 4 * kDragQuad * G * tan(deg * D2R)) - kDragLin) / (2 * kDragQuad) * 0.036; };
        m[0] = m[1] = 0; m[2] = kDragQuad > 0 ? at(20) : 240; m[3] = kDragQuad > 0 ? at(30) : 320; return;
    }
    const Profile& P = *h.pf; double lo = P.vs * 1.2, hi = (std::max)(P.vprop, lo);
    for (int i = 0; i < 30; i++) { const double v = (lo + hi) / 2, q = v * v / (P.vs * P.vs); (P.tw * (1 - v / P.vprop) > q * P.cd0 + P.kind / q ? lo : hi) = v; }
    m[0] = 0.76 * P.vs; m[1] = P.vs; m[2] = lo; m[3] = 1.25 * lo;
}
static double idleRpm(const Craft& h) { return (h.pf ? h.pf : h.hp)->rpmIdle; }
#include "heli_cabin.hpp"
// air16: what everybody must see of the pilot's levers, gear and flaps, rides in the vehicle's own state: SirenIndex of NetLC_ColdState. The game sends that struct
// from the driver to the server and on to everyone (late joiners too, no plugin needed on the server) and range-checks the index at every use; an aircraft has no siren.
static const int kLevers = 7700;
static int leversOf(bool gearDown, double flapSet) { return kLevers + (gearDown ? 0 : 1) + 2 * (int)lround(clampd(flapSet, 0, 1) * 2); }
static bool readLevers(int code, bool& gearDown, double& flapSet) { int k = code - kLevers; if (k < 0 || k > 11) return false; k %= 6; gearDown = !(k & 1); flapSet = (k >> 1) * 0.5; return true; }
// air19-24 sent the cabin light along (codes 7706-7711); still read, for a player with an older plugin
static void shareLevers(Craft& h, bool mine) {
    static uintptr_t s = api->find_object("ScriptStruct", "MTVehicleColdState", "/Script/MotorTown"), f = api->find_object("Function", "ServerSyncColdState", "MTVehicle");
    static const int oC = cVeh ? off(cVeh, "NetLC_ColdState") : -1, oS = s ? off(s, "SirenIndex") : -1, size = s ? get<int>(s + L().struct_child_props + 8) : 0, pS = f ? off(f, "ColdState") : -1, pM = f ? off(f, "bMulticast") : -1;
    static const bool ok = [] { const bool k = oC >= 0 && oS >= 0 && pS == 0 && size > oS && pM >= size && pM < 0x200; MT_LOG("aircraft: gear and flaps are %s", k ? "shown to the other players" : "NOT sent (the game's vehicle state looks different)"); return k; }();
    if (!ok) return;
    const int was = get<int>(h.v.o + oC + oS), code = leversOf(h.gearDown, h.flapSet);
    if (!mine) { readLevers(was, h.gearDown, h.flapSet); return; }
    if (was == code || now_s < h.nextShare) return;   // twice a second at most, should the server's older copy come back once
    h.nextShare = now_s + 0.5; wr(h.v.o + oC + oS, &code, 4);
    alignas(16) unsigned char q[0x240] = {0}; if (!api->read(h.v.o + oC, q, size)) return;
    q[pM] = 1; api->process_event(h.v.o, f, q);
}
static double wrap180(double a) { a = fmod(a, 360); return a > 180 ? a - 360 : a <= -180 ? a + 360 : a; }
static double follow(double cur, double want, double step) { const double d = wrap180(want - cur); return cur + clampd(d, -step, step); }
static void readProfile(Profile& p);
static void fly(Craft& h, double dt) {
    useHeli(h);
    uintptr_t v = h.v.o;
    bool anyDriver = false;
    const bool mine = drivenHere(v, anyDriver), ground0 = h.kind == HELI ? h.landed : h.agl < 80 && h.sub <= 0.02; unmanned(h, anyDriver, ground0); readEngine(h);
    const bool engOn = engineOn(h), ground = ground0;
    double& lever = h.kind == HELI ? h.coll : h.thr;
    if (!anyDriver && ground) lever = (std::max)(0.0, lever - dt);   // nobody aboard: back to idle
    if (anyDriver && !mine) lever = engOn ? clampd((rpmOf(v) - idleRpm(h)) / (fullRpm(h) - idleRpm(h)), 0, 1) : 0;   // someone else flies it: read their lever off the engine's (replicated) rpm
    h.level = lever;
    shareLevers(h, mine);
    wetEngines(h, dt);
    animate(h, dt);
    holdNeutral(v);
    padTick(h); sequence(h);
    if (oJake >= 0 && oEngComp >= 0) {   // no jake brake on an aircraft (the game lets it be toggled on the base truck's engine)
        uintptr_t e = get<uintptr_t>(v + oEngComp); int8_t z = 0;
        if (aliveObj(e) && get<int8_t>(e + oJake) != 0) wr(e + oJake, &z, 1);
    }
    if (h.kind == PLANE) dropGameDrag(h);
    const V vel0 = vec(v, fVel); const double gsp = len(V{vel0.x, vel0.y, 0});
    // brakes (air9): Space on the wheels; a gentle hold at idle and standstill; an empty parked aircraft stays put. No handbrake for a pilot
    const bool space = mine && held(VK_SPACE), back = mine && held(VK_CONTROL);
    h.brakes = ground && !h.floating && (anyDriver ? space || (lever < 0.02 && gsp < 50 && !back) : true);
    if (mine || !anyDriver) {
        setPedals(v, engOn ? governor(powerOf(h), rpmOf(v), fullRpm(h), idleRpm(h)) : 0, !h.brakes ? 0 : space && gsp > 300 ? 0.5 : 1, !anyDriver && ground ? 1 : 0);
    }
    if (anyDriver || !ground) noJump(v);
    if (mine) {
        hud.on = true;
        if (const double w = wheelTurned()) lever = clampd(lever + w * 0.05, 0, 1);
        clearLatch(v);
        if (pressed(kLevelKey)) { kSelfLevel = !kSelfLevel; iniSet(INI, L"General", L"SelfLevel", kSelfLevel ? L"1" : L"0", true); tip(kSelfLevel ? "SELF-LEVELLING ON" : "SELF-LEVELLING OFF"); MT_LOG("aircraft: self-levelling %s", kSelfLevel ? "on" : "off"); }
        pilotDoor(h);
        if (h.hasGear && pressed(kGearKey)) {
            if (!h.gearDown || h.agl > 150) { h.gearDown = !h.gearDown; MT_LOG("%s: gear %s (%.0f m above ground)", objName(classOf(v)).c_str(), h.gearDown ? "DOWN" : "UP", h.agl / 100); }
            else MT_LOG("%s: gear stays down -- weight on the wheels", objName(classOf(v)).c_str());
        }
    }
    const bool simulated = simulatesHere(v);
    discs(h, simulated);
    if (!simulated) return;
    burnFuel(h, dt, engOn, lever);
    uintptr_t root = 0; api->process_event(v, fRoot, &root);
    if (!aliveObj(root) || !api->is_a(classOf(root), cPrim)) return;
    unsigned char sim[0x20] = {0}; api->process_event(root, fIsSim, sim);
    if (!sim[oSimRet]) {
        if (h.flew && !h.heldAt) h.heldAt = now_s;
        shield(v, vec(v, fLoc), h.flew && now_s - h.heldAt < 20);
        if (!h.saidSim) { h.saidSim = true; MT_LOG("aircraft %s: its body is not simulating (held by the game) -- not flown", objName(classOf(v)).c_str()); }
        return;
    }
    h.saidSim = false;
    setCom(h, root, h.kind == PLANE ? h.pf->comX : kHeliComX);
    const bool keys = mine;
    unsigned char mq[0x20] = {0}; api->process_event(root, fMass, mq);
    float mf = 0; memcpy(&mf, mq + pMassRet, 4);
    const double m = mf > 1 ? mf : 1000;
    if (h.m0 <= 0 || m < h.m0) h.m0 = m;
    if (const double e = (h.pf ? h.pf : h.hp)->emptyKg) h.m0 = (std::min)(h.m0, e);   // bought or loaded with its freight aboard: the known empty mass, not the lightest it was seen
    V vel = vec(v, fVel); const V f = vec(v, fFwd), u = vec(v, fUp), r = vec(v, fRight), loc = vec(v, fLoc);
    if (!finite3(vel) || !finite3(f) || !finite3(u) || !finite3(r)) return;
    double gz = 0;
    const bool gnd = groundBelow(v, loc, &gz);
    double agl = gnd ? loc.z - gz : 1e6;
    h.agl = agl;
    V om0 = angVel(root); if (!finite3(om0)) return;
    if (h.heldAt) {   // the game held it after all: it flies on as it was
        if (h.flew && now_s - h.heldAt < 20 && len(loc - h.lastAt) < 10000 && len(vel) < 0.8 * len(h.lastVel)) { push(root, h.lastVel - vel, h.lastOm - om0); MT_LOG("aircraft %s: held in the air for %.1f s, given back its %.0f km/h", objName(classOf(v)).c_str(), now_s - h.heldAt, len(h.lastVel) * 0.036); vel = h.lastVel; om0 = h.lastOm; }
        h.heldAt = 0;
    }
    h.flew = h.sub <= 0 && inFlight(gnd, agl, len(vel), h.kind == HELI && !h.landed); shield(v, loc, h.flew); h.lastVel = vel; h.lastOm = om0; h.lastAt = loc;
    const double secs = h.kind == HELI && !h.hp->data ? kHeliFloatSec : (h.pf ? h.pf : h.hp)->floatSec;
    if (h.sub > 0.05) { if (h.wetT == 0 && len(vel) > 1500) h.wetT = 0.5 * secs; h.wetT += dt; h.dryT = 0; } else if ((h.dryT += dt) > 3) h.wetT = 0;   // a hard hit holes it
    const double vol = secs > 0 ? floodVol(m, h.wetT, secs) : h.kind == HELI ? kHeliFloatVol : h.pf->floats;
    WaterOut wo = waterForces(vol, m, h.sub, vel, f, u, om0, dt, (h.pf ? h.pf->hullDrag : 1) * skimDrag(vel, h.sub), secs > 0 && h.wetT > secs ? 0.6 : 1);
    if (const Band b = bandOf(h); (!h.pf || h.pf->hullDrag >= 1 /* a float plane has floatCore */) && loc.z - seaAt(loc) < 2000 && loc.z - seaAt(loc) > -b.z1 - 300) {   // air33: every part that is in the water pushes where it is
        static std::vector<Contact> cs; contactsOf(h, loc, f, r, u, cs); V com = u * ((b.z0 + b.z1) / 2);
        if (static const int oC = fCom ? off(fCom, "ReturnValue") : -1; oC >= 0) { alignas(16) unsigned char q[0x40] = {0}; api->process_event(root, fCom, q); V c; memcpy(&c, q + oC, 24); if (finite3(c) && len(c - loc) < 2000) com = c - loc; }
        const WaterOut q = partForces(cs, vel, om0, f, u, com, m, dt); wo = both(wo, q, dt);
    }
    h.floating = 1000 * vol >= m && h.sub > 0.02; h.sinking = 1000 * vol < m && h.sub > 0.3;
    PlaneOut po;
    if (h.kind == PLANE && agl < 80 && h.sub <= 0 && len(vel) < h.pf->vs * 0.6 / 0.036) if (const double k = tailStand(pitchOf(f), dot(om0, r * -1), 1.5)) push(root, V{}, r * -k);   // also parked and empty: that is when it is loaded
    if (!anyDriver && agl < 80 && len(vel) < 30 && lever < 0.001 && h.sub <= 0) return;   // parked and empty: leave the body asleep
    if (h.kind == HELI) flyHeli(h, dt, root, loc, vel, f, r, u, m, keys, anyDriver, agl, wo);
    else po = flyPlane(h, dt, root, loc, vel, f, r, u, m, agl, keys, wo);
    if (mine) {
        const V wind = windAt(loc, now_s);
        hud.kind = h.kind; hud.name = objName(classOf(v));
        hud.ias = (h.kind == PLANE ? po.ias : len(vel - wind)) * 0.036;
        hud.gs = len(V{vel.x, vel.y, 0}) * 0.036;
        hud.altSea = (loc.z - kSeaZ) / 100; hud.agl = (std::max)(0.0, (std::min)(agl, loc.z - seaAt(loc))) / 100; hud.vs = vel.z / 100;
        hud.hdg = fmod(atan2(f.y, f.x) / D2R + 90 + 360, 360);   // MT: north = -Y, so heading 0 at -Y, 90 at +X
        hud.pitch = pitchOf(f); hud.bank = bankOf(r, u);
        hud.thr = h.thr; hud.spool = h.spool; hud.rpm = rpmOf(v); hud.rpmFull = fullRpm(h); hud.rpmIdle = idleRpm(h); speedMarks(h, hud.mark); hud.engine = engOn; hud.flooded = h.flooded; hud.strike = now_s - h.strikeAt < 2; hud.brakes = h.brakes && space; hud.slung = h.slung; hud.hasDoor = anyMain(h, doorsOf(h));
        hud.coll = h.coll; hud.eng = h.eng; hud.flap = h.flapSet; hud.px = loc.x; hud.py = loc.y; hud.sinking = h.sinking; hud.reversing = h.reversing;
        if (fFuel) { struct { float r; } fr{-1}; api->process_event(v, fFuel, &fr); hud.fuel = fr.r; 
            static double next = 0; if (engOn && h.flew && now_s > next) { next = now_s + 60; MT_LOG("aircraft %s: fuel %.5f of its tank, lever %.2f, %.0f rpm, %.0f km/h", hud.name.c_str(), fr.r, lever, hud.rpm, hud.gs); } }   // what a minute of flight burns
        hud.aoa = po.aoa; hud.slip = po.slip; hud.stall = po.stall; hud.gload = h.kind == PLANE ? po.gload : 1;
        BtWeather bw; if (btWeather(loc.x, loc.y, loc.z, bw)) hud.hdg = fmod(hud.hdg + bw.compassErr + 720, 360);   // the compass swings in a storm's core
        {   // through the vertical bank and heading jump by half a turn: the instruments run over there the short way instead
            double* now[3] = {&hud.pitch, &hud.bank, &hud.hdg};
            for (int k = 0; k < 3; k++) { if (h.angles) *now[k] = follow(h.shown[k], *now[k], 540 * dt); h.shown[k] = *now[k]; }
            hud.bank = wrap180(hud.bank); hud.hdg = fmod(hud.hdg + 720, 360); h.angles = true;
        }
        hud.mass = m; hud.gearT = h.gearT; hud.gearDown = h.gearDown; hud.hasGear = h.hasGear; hud.floating = h.floating;
        hud.landed = h.kind == HELI ? h.landed : agl < 80;
        cockpit::frame(v, h.parts, hud.engine);
        instruments(h); flight::panel(h);
    }
}

#include "heli_garage.hpp"
#include "flight_data.hpp"
#if !defined(FLIGHT_FRAMEWORK) || defined(FLIGHT_PROBE)
#include "heli_probe.hpp"
#endif

static void tick(void*) {
    InterlockedExchange(&queued, 0);
    static long long frameWas = -1;
    static LARGE_INTEGER hz, at{};
    if (!hz.QuadPart) QueryPerformanceFrequency(&hz);
    LARGE_INTEGER t; QueryPerformanceCounter(&t);
    now_s = (double)t.QuadPart / hz.QuadPart;
    static const int oFr = off(fFrame, "ReturnValue");
    long long fr = 0;
    { unsigned char p[0x20] = {0}; api->process_event(sysCDO, fFrame, p); memcpy(&fr, p + oFr, 8); }
    if (fr == frameWas) return;
    const long long frames = frameWas >= 0 && fr > frameWas ? fr - frameWas : 1;
    double dt = at.QuadPart && frameWas >= 0 ? (double)(t.QuadPart - at.QuadPart) / hz.QuadPart : 0;
    dt = (std::min)(dt, 0.033333 * (frames < 3 ? frames : 3));
    frameWas = fr; at = t;
    if (dt <= 0) return;
    if (pressed(kInfoKey) && hud.on) infoOn = !infoOn;
    std::vector<std::pair<Ref, int>> list; std::unordered_map<uintptr_t, std::vector<Part>> parts;
    { std::lock_guard<std::mutex> g(lock); list = found; parts = partsFound; }
    pickPlayers();
    for (auto it = crafts.begin(); it != crafts.end();) it = alive(it->second.v) ? std::next(it) : crafts.erase(it);
    hud.on = false;
    for (auto& e : list) {
        const Ref& r = e.first;
        if (!alive(r)) continue;
        Craft& h = crafts[r.o];
        if (h.v.o != r.o || h.v.idx != r.idx) {
            h = Craft{}; h.v = r; h.kind = (Kind)e.second;
            { const Profile* q = nullptr; kindOf(classOf(r.o), &q); if (h.kind == PLANE) h.pf = q; else if (q) h.hp = q; }
            V vel = vec(r.o, fVel);
            if (running(r.o)) h.spool = 1;
            h.landed = !(h.spool > 0.9 && finite3(vel) && dot(vel, vel) > 200.0 * 200.0);
            MT_LOG("aircraft %s: %s%s", objName(classOf(r.o)).c_str(), h.kind == HELI ? "helicopter" : "plane, profile ", h.pf ? h.pf->sec.c_str() : h.hp->data ? h.hp->sec.c_str() : "");
        }
        auto pr = parts.find(r.o);
        if (pr != parts.end() && pr->second.size() != h.parts.size()) {
            h.parts = pr->second;
            h.hasGear = false;
            for (auto& p : h.parts) if (p.role == R_NOSEGEAR || p.role == R_MAINGEAR) h.hasGear = true;
            MT_LOG("aircraft %s: %zu moving parts%s", objName(classOf(r.o)).c_str(), h.parts.size(), h.hasGear ? ", retractable gear" : "");
        }
        fly(h, dt);
    }
    flight::carryTick(); cabinTick(); switchTick(); loadTick(); unloadTick(); waterFx();
    feedSound();
    fixGauges();
    keyHook(hud.on);
    gpanel::gameGauges(playerPC(), hud.on && kHud);
    static double nextRead = 0; if (hud.on && now_s >= nextRead) { nextRead = now_s + 0.2; car = gpanel::readings(playerPC()); }
    placeGarages();
#if !defined(FLIGHT_FRAMEWORK) || defined(FLIGHT_PROBE)   // the harness's command file: not in the shipped framework
    probeTick();
#endif
}

// ===================================================================== the instruments (AHUD.ReceiveDrawHUD) =========
namespace hudui {
using gpanel::V2; using gpanel::Col; using gpanel::Buf; using gpanel::canvas; using gpanel::font; using gpanel::ok; using gpanel::tried; using gpanel::K; using gpanel::init;
using gpanel::line; using gpanel::disc; using gpanel::box; using gpanel::roundBox; using gpanel::frame; using gpanel::text; using gpanel::tape; using gpanel::bar; using gpanel::lamp; using gpanel::dial;
using gpanel::WHITE; using gpanel::DIM; using gpanel::BG; using gpanel::AMBER; using gpanel::GREEN; using gpanel::RED; using gpanel::CYAN; using gpanel::YELLOW;
static const Col SKY{0.18f, 0.42f, 0.78f, 1}, EARTH{0.45f, 0.3f, 0.16f, 1};
// chord of a circle (centre cx,cy radius R) along a line through point p with direction d: endpoints, false if outside
static bool chord(double cx, double cy, double R, double px, double py, double dx, double dy, double* ax, double* ay, double* bx, double* by) {
    double ox = px - cx, oy = py - cy, b = ox * dx + oy * dy, c = ox * ox + oy * oy - R * R, disc_ = b * b - c;
    if (disc_ <= 0) return false;
    double s = sqrt(disc_);
    *ax = px + dx * (-b - s); *ay = py + dy * (-b - s); *bx = px + dx * (-b + s); *by = py + dy * (-b + s);
    return true;
}
// air9: the horizon on the screen (y down): direction d, the ground's side n, a point h on it. Bank right: the horizon's right
// end goes UP (it was drawn down: the middle instrument contradicted the aircraft)
struct Horizon { double dx, dy, nx, ny, hx, hy; };
static Horizon horizonOf(double cx, double cy, double ppd, double pitch, double bank) {
    const double b = bank * D2R; Horizon o{cos(b), -sin(b), sin(b), cos(b), 0, 0};
    o.hx = cx + o.nx * pitch * ppd; o.hy = cy + o.ny * pitch * ppd;
    return o;
}
static void attitude(double cx, double cy, double R) {
    disc(cx, cy, R + 3 * K, Col{0.1f, 0.1f, 0.12f, 1});
    disc(cx, cy, R, SKY);
    const double ppd = R / 30.0;   // px per degree of pitch
    const Horizon hz = horizonOf(cx, cy, ppd, hud.pitch, hud.bank);
    const double dx = hz.dx, dy = hz.dy, nx = hz.nx, ny = hz.ny, hx = hz.hx, hy = hz.hy;
    for (double k = (std::max)(0.0, -R - hud.pitch * ppd); k < R - hud.pitch * ppd; k += 3 * K) {   // the ground: chords parallel to the horizon, at any pitch
        double ax, ay, bx, by;
        if (chord(cx, cy, R - 1, hx + nx * k, hy + ny * k, dx, dy, &ax, &ay, &bx, &by)) line(ax, ay, bx, by, 3.4 * K, EARTH);
    }
    double ax, ay, bx, by;
    if (chord(cx, cy, R, hx, hy, dx, dy, &ax, &ay, &bx, &by)) line(ax, ay, bx, by, 2 * K, WHITE);
    for (int p = -80; p <= 80; p += 10) {   // pitch ladder
        if (!p) continue;
        double lx = hx - nx * p * ppd, ly = hy - ny * p * ppd, w = (p % 20 ? 0.18 : 0.3) * R;
        if ((lx - cx) * (lx - cx) + (ly - cy) * (ly - cy) > (R - 8) * (R - 8)) continue;
        line(lx - dx * w, ly - dy * w, lx + dx * w, ly + dy * w, 1.4 * K, WHITE);
    }
    line(cx - R * 0.55, cy, cx - R * 0.15, cy, 3 * K, AMBER); line(cx + R * 0.15, cy, cx + R * 0.55, cy, 3 * K, AMBER);   // the aircraft symbol
    disc(cx, cy, 3 * K, AMBER, 12);
    // bank scale
    for (int a : {-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60}) {
        double t = (a - 90) * D2R, r0 = R + 4 * K, r1 = R + (a % 30 ? 9 : 14) * K;
        line(cx + cos(t) * r0, cy + sin(t) * r0, cx + cos(t) * r1, cy + sin(t) * r1, 1.5 * K, WHITE);
    }
    double t = (-hud.bank - 90) * D2R;
    disc(cx + cos(t) * (R + 2 * K), cy + sin(t) * (R + 2 * K), 4 * K, AMBER, 3);
}
// air11 (the user: "roundish", "small text contrast between the key and what it does", no brackets, nothing explained): the key in
// amber, one or two words beside it. Fades in and out; on its own only for the first 12 s, then the info key (F1) shows it.
static void controls() {
    static double shown = 0; static ULONGLONG last = 0, first = 0;
    const ULONGLONG now = GetTickCount64();
    if (!first) first = now;
    static bool timed = true;
    if (timed && now - first > 12000) { timed = false; infoOn = false; }
    const double dt = last ? (std::min)(0.1, (now - last) / 1000.0) : 0; last = now;
#ifdef HELI_SELFTEST
    shown = infoOn ? 1 : 0; (void)dt;
#else
    shown = clampd(shown + (infoOn ? dt : -dt) / 0.2, 0, 1);
#endif
    const float al = (float)(shown * shown * (3 - 2 * shown));
    auto fade = [](Col c, float a) { c.a *= a; return c; };
    if (al <= 0) return;
    std::vector<std::pair<std::string, const char*>> L{{"E", "engine"}, {"Shift  Ctrl", hud.kind == PLANE ? "throttle" : "up, down"},
        {"W  S", hud.kind == PLANE ? "nose" : "forward, back"}, {"A  D", "roll"}, {keyName(kYawL) + "  " + keyName(kYawR), "turn"}, {"Space", "brakes"}};
    if (hud.kind == PLANE) L.push_back({keyName(kFlapKey) + "  " + keyName(kFlapUpKey), "flaps down, up"});
    L.push_back({keyName(kLevelKey), kSelfLevel ? "self-levelling: on" : "self-levelling: off"});
    if (hud.hasDoor) L.push_back({keyName(kDoorKey), "cargo door"});
    if (hud.hasGear) L.push_back({keyName(kGearKey), "gear"});
    const double px = 24 * K, py = 1080 * K * 0.2, lh = 24 * K, pad = 14 * K, col = 104 * K;
    roundBox(px, py, px + 232 * K, py + 2 * pad + lh * L.size(), 14 * K, fade(BG, al));
    for (size_t i = 0; i < L.size(); i++) {
        const double y = py + pad + lh * (i + 0.5);
        text(L[i].first.c_str(), px + pad, y, 0.95, fade(AMBER, al), false);
        text(L[i].second, px + pad + col, y, 0.95, fade(WHITE, al), false);
    }
}
// Bottom centre, between the chat / minimap and where the game's own speedometer was (hidden while this is up). 29 Dec: the user wants
// speed and rpm as instruments of this panel. Lamps instead of status words. The offline test draws it and checks the box of everything drawn.
static void draw(int W, int H) {
    gpanel::drawnAt = GetTickCount64();
    char b[96];
    const double R = 68 * K, cx = W / 2.0, cy = H - 142 * K, D = 58 * K, top = cy - 66 * K;
    const bool plane = hud.kind == PLANE;
    attitude(cx, cy, R);
    {   // airspeed: white = flaps may be down, green = normal, yellow = careful, red line = never faster
        const double* m = hud.mark;
        gpanel::Dial d = gpanel::scale("KM/H", m[3] * 1.08);
        d.bands = {{m[1], m[2], GREEN}, {m[2], m[3], YELLOW}}; d.redLines = {m[3]};
        if (plane) d.bands.push_back({m[0], (std::min)(1.9 * m[1], m[2]), WHITE, 4});
        snprintf(b, sizeof b, "%.0f", hud.ias); dial(cx - R - 18 * K - D, cy, D, d, hud.ias, b, hud.stall || hud.ias > m[3] ? RED : WHITE);
    }
    const double tx = cx + R + 18 * K, tw = 84 * K, th = 62 * K, x2 = tx + tw + 6 * K, dx = x2 + tw + 10 * K + D;
    snprintf(b, sizeof b, "%.0f", hud.altSea); tape(tx, top, tw, th, "ALTITUDE m", b, "", WHITE);
    if (hud.agl < 1000) snprintf(b, sizeof b, "%.0f", hud.agl); else strcpy(b, "-");
    tape(x2, top, tw, th, "GROUND m", b, "", hud.agl < 30 && !hud.landed ? AMBER : WHITE);
    snprintf(b, sizeof b, "%+.1f", hud.vs); tape(tx, cy + 4 * K, tw, th, "CLIMB m/s", b, "", fabs(hud.vs) > 8 ? AMBER : WHITE);
    snprintf(b, sizeof b, "%03.0f", hud.hdg); tape(x2, cy + 4 * K, tw, th, "HEADING", b, "", CYAN);
    if (plane) {
        gpanel::Dial d = gpanel::scale("RPM x100", hud.rpmFull * 1.15, 100);
        d.bands = {{hud.rpmIdle, hud.rpmFull * 1.02, GREEN}}; d.redLines = {hud.rpmFull * 1.05};
        snprintf(b, sizeof b, "%.0f", hud.rpm); dial(dx, cy, D, d, hud.rpm, b, hud.rpm > hud.rpmFull * 1.05 ? RED : WHITE);
    } else {
        gpanel::Dial d = gpanel::scale("ROTOR %", 110);
        d.bands = {{75, 95, YELLOW}, {95, 104, GREEN}}; d.redLines = {75, 107};
        snprintf(b, sizeof b, "%.0f", hud.spool * 100); dial(dx, cy, D, d, hud.spool * 100, b, hud.spool < 0.75 && !hud.landed ? RED : WHITE);
    }
    // the levers: throttle / collective, fuel, coolant
    const double bw = 16 * K, by = top + 18 * K, bh = 2 * th - 32 * K; double bx = cx - R - 18 * K - 2 * D - 31 * K;
    const double lx = bx; bar(bx, by, bw, bh, plane ? hud.thr : hud.coll, plane ? "THR" : "COLL", plane ? hud.engine ? GREEN : DIM : AMBER);
    if (!plane) { const double hy = by + bh - 2 * K - (bh - 4 * K) * clampd(1.0 / (std::max)(kLiftMax, 0.1), 0, 1); line(lx - 3 * K, hy, lx + bw + 3 * K, hy, 2 * K, WHITE); }   // the collective that hovers
    if (hud.fuel >= 0) bar(bx -= 30 * K, by, bw, bh, hud.fuel, "FUEL", hud.fuel < 0.15 ? RED : CYAN);
    if (car.temp >= 0) bar(bx -= 30 * K, by, bw, bh, car.temp, "TEMP", car.hot ? RED : CYAN);
    // the lamps
    struct L { const char* t; bool on; Col c; }; std::vector<L> ls;
    const bool moving = hud.gearT > 0.01 && hud.gearT < 0.99, low = hud.gearT < 0.5 && hud.agl < 60 && hud.vs < -1;
    if (plane) ls.push_back({"STALL", hud.stall, RED});
    if (hud.hasGear) ls.push_back({"GEAR", moving || low || hud.gearT > 0.5, low && !moving ? RED : moving ? AMBER : GREEN});
    if (plane) ls.push_back({hud.flap > 0.75 ? "FLAP 2" : hud.flap > 0 ? "FLAP 1" : "FLAPS", hud.flap > 0, CYAN});
    ls.push_back({"BRAKE", hud.brakes || car.brakes, car.brakes ? RED : AMBER});
    ls.push_back({"REVERSE", hud.reversing, AMBER});
    if (!plane) ls.push_back({"HOOK", hud.slung, CYAN});
    ls.push_back({"ENGINE", !hud.engine || hud.flooded || car.engine, hud.flooded || car.engine ? RED : AMBER});
    ls.push_back({plane ? "PROP" : "ROTOR", hud.strike, RED});
    ls.push_back({"COOLANT", car.radiator || car.hot, RED});
    ls.push_back({"BODY", car.body, RED});
    ls.push_back({"TYRES", car.tyres, RED});
    ls.push_back({"WATER", hud.floating || hud.sinking, hud.sinking ? RED : CYAN});
    const double lw = 58 * K, step = 62 * K, y0 = cy + R + 18 * K; double l0 = (cx - R - 18 * K - 2 * D - 100 * K + dx + D) / 2 - (step * ls.size() - 4 * K) / 2;
    for (auto& l : ls) { lamp(l0, y0, lw, 20 * K, l.t, l.on, l.c); l0 += step; }
    const double sy = top - 40 * K;
    {   // where am I (the user: show the position): the nearest airfield's distance and bearing
        struct AF { const char* n; double x, y; };
        static const AF afs[] = {{"Mangalia Airport", -1830996, -1572139}, {"Jeju Airport", -92275, -145336}, {"Military Base", -52868, -57407}};
        const AF* best = &afs[0]; double bd = 1e18;
        for (auto& a : afs) { double d = hypot(a.x - hud.px, a.y - hud.py); if (d < bd) { bd = d; best = &a; } }
        const double brg = fmod(atan2(best->y - hud.py, best->x - hud.px) / D2R + 90 + 360, 360);   // north = -Y
        char t[128]; snprintf(t, sizeof t, "%s  %.1f km  bearing %03.0f", best->n, bd / 1e5, brg);
        roundBox(cx - 150 * K, sy - 12 * K, cx + 150 * K, sy + 12 * K, 11 * K, BG); text(t, cx, sy, 0.85, WHITE);
    }
    controls();
}
static int onDrawHUD(uintptr_t hudObj, uintptr_t func, void* parms, void*) {
    spinAll();   // every rendered frame (the rotor-stutter fix): the tick queue can miss one
    if (!kHud || (!hud.on && now_s > tipUntil)) return 0;
    int W, H; if (!gpanel::begin(hudObj, func, parms, &W, &H)) return 0;
    static bool said = false;
    if (!said) { said = true; MT_LOG("instruments: drawing (%dx%d)", W, H); }
    if (hud.on) draw(W, H);
    if (now_s < tipUntil) { const double y = H - (hud.on ? 288 : 250) * K, w = (24 + 11.0 * tipText.size()) * K / 2; roundBox(W / 2.0 - w, y - 16 * K, W / 2.0 + w, y + 16 * K, 14 * K, BG); text(tipText.c_str(), W / 2.0, y, 1.05, tipWarn ? AMBER : WHITE); }
    return 0;
}
}  // namespace hudui

// ===================================================================== the cockpit panel (25 Dec 2026) ==============
// The user: real dashboards IN FRONT in first person too, not only the HUD. Every aircraft carries QX_AirDash (dash/make_dash.py:
// a 1.0 x 0.5 m face in slot DashFace on the game's dial material M_WidgetRender, texture parameter "Texture"). While this
// machine's player flies it, six round gauges are drawn into a 1024x512 render target ~15 times a second (sub_dash.hpp's
// recipe): airspeed, attitude, altimeter / vertical speed, heading, engine rpm + fuel. Engine off = a dark panel.
namespace cockpit {
using namespace hudui;
static uintptr_t renderCDO, fCreateRT, fClear, fBegin, fEnd, fMid, fMatIdx, fTex, fScalar;
static int pC_Ctx, pC_W, pC_H, pC_Fmt, pC_Clear, pC_Ret, pK_Ctx, pK_RT, pK_Col, pB_Ctx, pB_RT, pB_Canvas, pB_Ctxt, pE_Ctx, pE_Ctxt,
           pM_Elem, pM_Src, pM_Ret, pI_Name, pI_Ret, pT_Name, pT_Val, pS_Name, pS_Val;
static volatile LONG nFace, nTex, nEmis, nOpac, nAtt;
static bool ok, tried;
struct Panel { Ref comp, rt; uintptr_t mid = 0; double next = 0; bool said = false; int mode = -1; };   // mode 0 DashFace (six gauges), 1 AttFace (air5: the horizon only)
static std::unordered_map<uintptr_t, Panel> panels;
static void prewarm() {   // name_index walks the whole FName pool: off the game thread, once
    if (!nFace && !nAtt) InterlockedExchange(&nFace, api->name_index("DashFace"));
    if (!nAtt) InterlockedExchange(&nAtt, api->name_index("AttFace"));
    if (!nTex) InterlockedExchange(&nTex, api->name_index("Texture"));
    if (!nEmis) InterlockedExchange(&nEmis, api->name_index("EmissiveMultiplier"));
    if (!nOpac) InterlockedExchange(&nOpac, api->name_index("Additional Opacity"));
}
static void init() {
    tried = true;
    if (!hudui::tried) hudui::init();
    auto fn = [](const char* n, const char* o) { return api->find_object("Function", n, o); };
    renderCDO = api->find_object("KismetRenderingLibrary", "Default__KismetRenderingLibrary", "/Script/Engine");
    fCreateRT = fn("CreateRenderTarget2D", "KismetRenderingLibrary"); fClear = fn("ClearRenderTarget2D", "KismetRenderingLibrary");
    fBegin = fn("BeginDrawCanvasToRenderTarget", "KismetRenderingLibrary"); fEnd = fn("EndDrawCanvasToRenderTarget", "KismetRenderingLibrary");
    fMid = fn("CreateDynamicMaterialInstance", "PrimitiveComponent"); fMatIdx = fn("GetMaterialIndex", "PrimitiveComponent");
    fTex = fn("SetTextureParameterValue", "MaterialInstanceDynamic"); fScalar = fn("SetScalarParameterValue", "MaterialInstanceDynamic");
    if (!renderCDO || !fCreateRT || !fClear || !fBegin || !fEnd || !fMid || !fMatIdx || !fTex || !fScalar || !hudui::ok) { MT_LOG("cockpit panel: FAILED, engine functions not found"); return; }
    pC_Ctx = off(fCreateRT, "WorldContextObject"); pC_W = off(fCreateRT, "Width"); pC_H = off(fCreateRT, "Height");
    pC_Fmt = off(fCreateRT, "Format"); pC_Clear = off(fCreateRT, "ClearColor"); pC_Ret = off(fCreateRT, "ReturnValue");
    pK_Ctx = off(fClear, "WorldContextObject"); pK_RT = off(fClear, "TextureRenderTarget"); pK_Col = off(fClear, "ClearColor");
    pB_Ctx = off(fBegin, "WorldContextObject"); pB_RT = off(fBegin, "TextureRenderTarget"); pB_Canvas = off(fBegin, "Canvas"); pB_Ctxt = off(fBegin, "Context");
    pE_Ctx = off(fEnd, "WorldContextObject"); pE_Ctxt = off(fEnd, "Context");
    pM_Elem = off(fMid, "ElementIndex"); pM_Src = off(fMid, "SourceMaterial"); pM_Ret = off(fMid, "ReturnValue");
    pI_Name = off(fMatIdx, "MaterialSlotName"); pI_Ret = off(fMatIdx, "ReturnValue");
    pT_Name = off(fTex, "ParameterName"); pT_Val = off(fTex, "Value"); pS_Name = off(fScalar, "ParameterName"); pS_Val = off(fScalar, "Value");
    int v[] = {pC_Ctx, pC_W, pC_H, pC_Fmt, pC_Ret, pK_Ctx, pK_RT, pB_Ctx, pB_RT, pB_Canvas, pB_Ctxt, pE_Ctx, pE_Ctxt, pM_Elem, pM_Ret, pI_Name, pI_Ret, pT_Name, pT_Val, pS_Name, pS_Val};
    for (int o : v) if (o < 0) { MT_LOG("cockpit panel: FAILED, a parameter was not found"); return; }
    ok = true;
    MT_LOG("cockpit panel: ready");
}
struct FN { uint32_t idx, num; };
static void dial(double cx, double cy, double R, const char* title, const char* unit, double v, double lo, double hi, double step, double major,
                 const char* fmt, double a0 = -135, double a1 = 135) {
    disc(cx, cy, R + 6, Col{0.18f, 0.18f, 0.2f, 1}); disc(cx, cy, R, Col{0.02f, 0.02f, 0.025f, 1});
    auto ang = [&](double x) { return (a0 + (a1 - a0) * (clampd(x, lo, hi) - lo) / (hi - lo)) * D2R; };
    for (double x = lo; x <= hi + 1e-6; x += step) {
        bool big = fmod(fabs(x - lo) + 1e-6, major) < 1e-3;
        double a = ang(x), sn = sin(a), cs = -cos(a);
        line(cx + sn * (big ? R * 0.80 : R * 0.88), cy + cs * (big ? R * 0.80 : R * 0.88), cx + sn * R * 0.96, cy + cs * R * 0.96, big ? 4 : 2, WHITE);
        if (big) { char t[16]; snprintf(t, sizeof t, fmt, x); text(t, cx + sn * R * 0.64, cy + cs * R * 0.64, 1.25, WHITE); }
    }
    text(title, cx, cy - R * 0.32, 1.1, AMBER);
    text(unit, cx, cy + R * 0.30, 1.0, DIM);
    double a = ang(v);
    line(cx, cy, cx + sin(a) * R * 0.86, cy - cos(a) * R * 0.86, 6, Col{1, 0.95f, 0.85f, 1});
    disc(cx, cy, 10, Col{0.6f, 0.6f, 0.62f, 1}, 16);
}
static void paintPanel(uintptr_t world, uintptr_t rt, bool on) {
    { Buf p; p.set(pK_Ctx, world); p.set(pK_RT, rt); p.set(pK_Col, Col{0.01f, 0.01f, 0.012f, 1}); api->process_event(renderCDO, fClear, p.b); }
    if (!on) return;
    Buf b; b.set(pB_Ctx, world); b.set(pB_RT, rt);
    api->process_event(renderCDO, fBegin, b.b);
    uintptr_t cv = 0; memcpy(&cv, b.b + pB_Canvas, 8);
    if (cv) {
        hudui::canvas = cv; const double keepK = hudui::K; hudui::K = 1;
        const double R = 108;
        char t[32];
        const bool pl = hud.kind == PLANE;
        dial(170, 128, R, "AIRSPEED", "km/h", hud.ias, 0, pl ? 400 : 300, pl ? 20 : 10, pl ? 100 : 50, "%.0f");
        attitude(512, 128, R);
        snprintf(t, sizeof t, "%.0f m", hud.altSea);
        dial(854, 128, R, "ALT x100", t, fmod((std::max)(hud.altSea, 0.0), 1000) / 100, 0, 10, 0.5, 1, "%.0f", 0, 360);
        dial(170, 384, R, "CLIMB", "m/s", hud.vs, -20, 20, 2.5, 10, "%.0f", -170, -10);
        // heading: a rose that turns, the lubber line on top
        disc(512, 384, R + 6, Col{0.18f, 0.18f, 0.2f, 1}); disc(512, 384, R, Col{0.02f, 0.02f, 0.025f, 1});
        static const char* card[] = {"N", "3", "6", "E", "12", "15", "S", "21", "24", "W", "30", "33"};
        for (int k = 0; k < 36; k++) {
            double a = (k * 10 - hud.hdg) * D2R, sn = sin(a), cs = -cos(a);
            line(512 + sn * R * (k % 3 ? 0.88 : 0.78), 384 + cs * R * (k % 3 ? 0.88 : 0.78), 512 + sn * R * 0.96, 384 + cs * R * 0.96, k % 3 ? 2 : 4, WHITE);
            if (k % 3 == 0) text(card[k / 3], 512 + sn * R * 0.62, 384 + cs * R * 0.62, k % 9 ? 1.1 : 1.4, k % 9 ? WHITE : AMBER);
        }
        line(512, 384 - R, 512, 384 - R * 0.7, 5, AMBER);
        snprintf(t, sizeof t, "%03.0f", hud.hdg); text(t, 512, 384 + R * 0.18, 1.4, CYAN);
        dial(854, 384, R, "ENGINE", "rpm", hud.rpm, 0, 3000, 250, 1000, "%.0f");
        if (hud.fuel >= 0) {   // fuel: a short bar under the rpm dial's hub
            box(854 - 50, 384 + R * 0.48, 854 + 50, 384 + R * 0.62, Col{0.15f, 0.15f, 0.17f, 1});
            box(854 - 48, 384 + R * 0.5, 854 - 48 + 96 * clampd(hud.fuel, 0, 1), 384 + R * 0.6, hud.fuel < 0.15 ? RED : CYAN);
            text("FUEL", 854, 384 + R * 0.75, 0.9, DIM);
        }
        if (hud.hasGear) text(hud.gearT > 0.99 ? "GEAR DOWN" : hud.gearT < 0.01 ? "GEAR UP" : "GEAR ...", 512, 250, 1.0, hud.gearT > 0.99 ? GREEN : hud.gearT < 0.01 ? DIM : AMBER);
        if (hud.stall) text("STALL", 512, 262, 1.4, RED);
        hudui::K = keepK; hudui::canvas = 0;
    }
    Buf e; e.set(pE_Ctx, world); memcpy(e.b + pE_Ctxt, b.b + pB_Ctxt, 16);
    api->process_event(renderCDO, fEnd, e.b);
}
// air5: the v2 panel's horizon face, 512 x 512, the same look as the HUD's (engine off: dark)
static void paintAtt(uintptr_t world, uintptr_t rt, bool on) {
    { Buf p; p.set(pK_Ctx, world); p.set(pK_RT, rt); p.set(pK_Col, Col{0.01f, 0.01f, 0.012f, 1}); api->process_event(renderCDO, fClear, p.b); }
    if (!on) return;
    Buf b; b.set(pB_Ctx, world); b.set(pB_RT, rt);
    api->process_event(renderCDO, fBegin, b.b);
    uintptr_t cv = 0; memcpy(&cv, b.b + pB_Canvas, 8);
    if (cv) { hudui::canvas = cv; const double keepK = hudui::K; hudui::K = 2.4; attitude(256, 256, 200); hudui::K = keepK; hudui::canvas = 0; }
    Buf e; e.set(pE_Ctx, world); memcpy(e.b + pE_Ctxt, b.b + pB_Ctxt, 16);
    api->process_event(renderCDO, fEnd, e.b);
}
// one frame, game thread: the panel of the craft this machine's player flies
static void frame(uintptr_t veh, const std::vector<Part>& parts, bool on) {
    if (!tried) init();
    if (!ok || !nTex || (!nFace && !nAtt)) return;   // air9: the v2 panel has no DashFace, so waiting for that name left its horizon dark
    const Part* dp = nullptr;
    for (auto& p : parts) if (p.role == R_DASH && alive(p.c)) { dp = &p; break; }
    if (!dp) return;
    Panel& pn = panels[veh];
    if (pn.comp.o != dp->c.o) pn = Panel{}, pn.comp = dp->c;
    if (now_s < pn.next) return;
    pn.next = now_s + 1.0 / 15;
    if (pn.mode < 0) {   // which face this panel has: the lab's DashFace (all gauges) or the v2 panel's AttFace (the horizon)
        auto slot = [&](LONG nm) { Buf q; q.set(pI_Name, FN{(uint32_t)nm, 0}); api->process_event(pn.comp.o, fMatIdx, q.b); int i = -1; memcpy(&i, q.b + pI_Ret, 4); return i; };
        int idx = nFace ? slot(nFace) : -1; pn.mode = 0;
        if (idx < 0 && nAtt) { idx = slot(nAtt); pn.mode = 1; }
        if (idx < 0) { if (!pn.said) { pn.said = true; MT_LOG("cockpit panel: no DashFace / AttFace slot on %s", objName(pn.comp.o).c_str()); } pn.mode = -2; return; }
        Buf p; p.set(pC_Ctx, veh); p.set(pC_W, pn.mode ? 512 : 1024); p.set(pC_H, 512); p.set(pC_Fmt, (uint8_t)6); p.set(pC_Clear, Col{0, 0, 0, 1});
        api->process_event(renderCDO, fCreateRT, p.b);
        uintptr_t rt = 0; memcpy(&rt, p.b + pC_Ret, 8);
        pn.rt = refOf(rt);
        if (!rt) return;
        Buf m; m.set(pM_Elem, idx); m.set(pM_Src, (uintptr_t)0); api->process_event(pn.comp.o, fMid, m.b);
        memcpy(&pn.mid, m.b + pM_Ret, 8);
        if (!pn.mid) return;
        { Buf t; t.set(pT_Name, FN{(uint32_t)nTex, 0}); t.set(pT_Val, pn.rt.o); api->process_event(pn.mid, fTex, t.b); }
        if (nEmis) { Buf t; t.set(pS_Name, FN{(uint32_t)nEmis, 0}); t.set(pS_Val, 1.6f); api->process_event(pn.mid, fScalar, t.b); }
        if (nOpac) { Buf t; t.set(pS_Name, FN{(uint32_t)nOpac, 0}); t.set(pS_Val, 1.0f); api->process_event(pn.mid, fScalar, t.b); }
        MT_LOG("cockpit panel: drawing %s on %s", pn.mode ? "the horizon" : "the gauges", objName(classOf(veh)).c_str());
    }
    if (pn.mode < 0 || !pn.mid || !alive(pn.rt)) return;
    if (pn.mode == 1) { paintAtt(veh, pn.rt.o, on); return; }
    paintPanel(veh, pn.rt.o, on);
}
}  // namespace cockpit

static void readProfile(Profile& p) {
    const wchar_t* sw = nullptr; std::wstring ws(p.sec.begin(), p.sec.end()); sw = ws.c_str();
    std::wstring m = srcGet(sw, L"Match");
    std::string cur;
    p.match.clear();
    for (wchar_t c : m + L"|") { if (c == L'|') { if (!cur.empty()) p.match.push_back(lower(cur)); cur.clear(); } else if (c != L' ') cur += (char)c; }
    struct { const wchar_t* k; double* v; } nums[] = {
        {L"StallKmh", &p.vs}, {L"ThrustToWeight", &p.tw}, {L"PropTopKmh", &p.vprop}, {L"Cd0", &p.cd0}, {L"InducedK", &p.kind},
        {L"StallAoA", &p.aStall}, {L"ZeroLiftAoA", &p.a0}, {L"PitchRate", &p.pitchRate}, {L"RollRate", &p.rollRate}, {L"YawK", &p.yawK},
        {L"SideK", &p.sideK}, {L"GearDrag", &p.gearDrag}, {L"GearSeconds", &p.gearTime}, {L"GearLift", &p.gearLift}, {L"CenterOfMassX", &p.comX},
        {L"PropRpm", &p.propRpm}, {L"ThrottleRate", &p.thrRate}, {L"NoseGearUpPitch", &p.noseUp}, {L"MainGearUpPitch", &p.mainUp},
        {L"GearDoorOpen", &p.doorOpen}, {L"LevelK", &p.levelK}, {L"TrimK", &p.trimK}, {L"StallDrop", &p.stallDrop}, {L"GameDragK", &p.gameDragK}, {L"PathK", &p.pathK}, {L"GameDragAir", &p.gameDragAir}, {L"RotateMaxDeg", &p.rotMax},
        {L"EngineIdle", &p.idle}, {L"EngineUp", &p.engUp}, {L"EngineDown", &p.engDown}, {L"FloatVolume", &p.floats}, {L"AileronDeg", &p.ailDeg},
        {L"ElevatorDeg", &p.elevDeg}, {L"RudderDeg", &p.rudDeg}, {L"FlapDeg", &p.flapDeg}, {L"NoseSteerDeg", &p.steerDeg},
        {L"ControlLag", &p.ctlLag}, {L"Inertia", &p.inertia}, {L"EmptyKg", &p.emptyKg}, {L"FloatSeconds", &p.floatSec}};
    for (auto& e : nums) *e.v = srcNum(sw, e.k, *e.v);
    p.engUp = (std::max)(p.engUp, 0.1); p.engDown = (std::max)(p.engDown, 0.1);
    { std::wstring c = srcGet(sw, L"Camera"); if (swscanf(c.c_str(), L"%lf,%lf,%lf", &p.cam[0], &p.cam[1], &p.cam[2]) == 3) p.camSet = true; }
    p.lights = srcGet(sw, L"Lights");
}

static Profile cessnaDefaults() {
    Profile c; c.sec = "Cessna";
    c.vs = 85; c.tw = 0.45; c.vprop = 540; c.cd0 = 0.035; c.kind = 0.07; c.propRpm = 2400; c.gearDrag = 0;
    c.ctlLag = 0.35; c.inertia = 0.25; c.pitchRate = 32; c.rollRate = 60; c.emptyKg = 2735; c.floatSec = 20;
    c.floats = 2.0;   // floats on its hull. The cockpit camera is the blueprint's own (air9: the model is moving it); [Cessna] Camera= overrides
    return c;
}
static Profile airlinerDefaults() {
    Profile a; a.sec = "Airliner";
    a.vs = 140; a.tw = 0.5; a.vprop = 760; a.cd0 = 0.03; a.kind = 0.06; a.pitchRate = 20; a.rollRate = 34; a.ctlLag = 0.7; a.inertia = 0.6; a.emptyKg = 15535; a.floatSec = 30; a.sideK = 0.7; a.rotMax = 6.5; a.propRpm = 1500;
    a.gearDrag = 0.025; a.gearTime = 7; a.gearLift = 180; a.thrRate = 0.35; a.levelK = 0.6;
    a.idle = 0.3; a.engUp = 2.0; a.engDown = 2.5;                       // air10: 9 / 18 s read as a lever that is not connected
    a.floats = 22; a.gameDragAir = 1.0;   // air7: it lost 40 km/h a second after lift-off (25 Dec)
    return a;
}

static DWORD WINAPI run(LPVOID) {
    if (!api->wait_engine(INFINITE)) return 0;
    cVeh = api->find_object("Class", "MTVehicle", "/Script/MotorTown");
    cPrim = api->find_object("Class", "PrimitiveComponent", "/Script/Engine");
    cPlayerCtrl = api->find_object("Class", "PlayerController", "/Script/Engine");
    auto fn = [](const char* n, const char* o) { return api->find_object("Function", n, o); };
    fLoc = fn("K2_GetActorLocation", "Actor"); fFwd = fn("GetActorForwardVector", "Actor"); fRight = fn("GetActorRightVector", "Actor");
    fUp = fn("GetActorUpVector", "Actor"); fVel = fn("GetVelocity", "Actor"); fRoot = fn("K2_GetRootComponent", "Actor");
    fHasAuth = fn("HasAuthority", "Actor"); fIsLocalCtrl = fn("IsLocalController", "Controller");
    fMass = fn("GetMass", "PrimitiveComponent"); fImpulse = fn("AddImpulse", "PrimitiveComponent");
    fAngImp = fn("AddAngularImpulseInRadians", "PrimitiveComponent"); fAngVel = fn("GetPhysicsAngularVelocityInRadians", "PrimitiveComponent");
    fWake = fn("WakeAllRigidBodies", "PrimitiveComponent"); fIsSim = fn("IsSimulatingPhysics", "SceneComponent");
    fSetRelRot = fn("K2_SetRelativeRotation", "SceneComponent"); fSetRelLoc = fn("K2_SetRelativeLocation", "SceneComponent");
    fFrame = fn("GetFrameCount", "KismetSystemLibrary"); fTrace = fn("LineTraceSingle", "KismetSystemLibrary");
    fCom = fn("GetCenterOfMass", "PrimitiveComponent"); fSetCom = fn("SetCenterOfMass", "PrimitiveComponent");
    fFuel = fn("GetFuelRatio", "MTVehicle"); fCompLoc = fn("K2_GetComponentLocation", "SceneComponent"); gsCDO = api->find_object("GameplayStatics", "Default__GameplayStatics", "/Script/Engine"); fSetLoc = fn("K2_SetActorLocation", "Actor"); fSetLocRot = fn("K2_SetActorLocationAndRotation", "Actor");
    fSetLinVel = fn("SetPhysicsLinearVelocity", "PrimitiveComponent"); fSetAngVel = fn("SetPhysicsAngularVelocityInRadians", "PrimitiveComponent");
    fRent = fn("ServerRent", "MotorTownPlayerController"); fEnterSeat = fn("ServerEnterVehicleBySeatName", "MotorTownPlayerController");
    fEnter = fn("ServerEnterVehicle", "MotorTownPlayerController"); fStarter = fn("SetStarterOn", "MTEngineComponent");
    sysCDO = api->find_object("KismetSystemLibrary", "Default__KismetSystemLibrary", "/Script/Engine");
    cPointLight = api->find_object("Class", "PointLightComponent", "/Script/Engine");
    fAddComp = fn("AddComponentByClass", "Actor"); fFinishComp = fn("FinishAddComponent", "Actor");
    fLightI = fn("SetIntensity", "LightComponent"); fLightC = fn("SetLightColor", "LightComponent");
    fLightR = fn("SetAttenuationRadius", "LocalLightComponent"); fLightU = fn("SetIntensityUnits", "LocalLightComponent");
    fShadows = fn("SetCastShadows", "LightComponentBase");
    if (fIsSim) oSimRet = off(fIsSim, "ReturnValue");
    if (fMass) pMassRet = off(fMass, "ReturnValue");
    if (fImpulse) { pImp = off(fImpulse, "Impulse"); pImpVel = off(fImpulse, "bVelChange"); }
    if (fAngImp) { pAng = off(fAngImp, "Impulse"); pAngVel = off(fAngImp, "bVelChange"); }
    if (fAngVel) pAngVelRet = off(fAngVel, "ReturnValue");
    if (fSetRelRot) pRot = off(fSetRelRot, "NewRotation");
    if (fSetRelLoc) pRelLoc = off(fSetRelLoc, "NewLocation");
    if (uintptr_t cScene = api->find_object("Class", "SceneComponent", "/Script/Engine")) oRelLoc = off(cScene, "RelativeLocation");
    if (uintptr_t sHit = api->find_object("ScriptStruct", "HitResult", "/Script/Engine")) hImp = off(sHit, "ImpactPoint");
    if (cVeh) { oMoveOwner = off(cVeh, "Net_MovementOwnerPC"); oEngComp = off(cVeh, "EngineComponent"); }
    if (uintptr_t cPawn = api->find_object("Class", "Pawn", "/Script/Engine")) { oPawnCtrl = off(cPawn, "Controller"); oPawnState = off(cPawn, "PlayerState"); }
    if (uintptr_t cCtl = api->find_object("Class", "Controller", "/Script/Engine")) oCtlPawn = off(cCtl, "Pawn");
    uintptr_t cEng = api->find_object("Class", "MTEngineComponent", "/Script/MotorTown"), sHot = api->find_object("ScriptStruct", "MTEngineHotState", "/Script/MotorTown");
    if (cEng && sHot) { int a = off(cEng, "NetLC_EngineHotState"), b = off(sHot, "CurrentRPM"), j = off(sHot, "JakeBrake"), ig = off(sHot, "bIgnitionOn"); if (a >= 0 && ig >= 0) oIgn = a + ig; if (a >= 0 && b >= 0) oRpm = a + b; if (a >= 0 && j >= 0) oJake = a + j; }
#ifndef FLIGHT_FRAMEWORK
    std::wstring w = iniGet(INI, L"Helicopter", L"Vehicles");
    if (w.empty()) { w = L"helicopter"; iniSet(INI, L"Helicopter", L"Vehicles", w.c_str()); }
    std::string cur;
    for (wchar_t c : w + L"|") { if (c == L'|') { if (!cur.empty()) words.push_back(lower(cur)); cur.clear(); } else if (c != L' ') cur += (char)c; }
#endif
    struct { const wchar_t* k; double* v; } nums[] = {
        {L"LiftMax", &kLiftMax}, {L"Climb", &kClimb}, {L"Descend", &kDescend}, {L"AutoDescend", &kAutoDescend}, {L"VzGain", &kVzGain},
        {L"PitchMax", &kPitchMax}, {L"BankMax", &kBankMax}, {L"YawMax", &kYawMax}, {L"AttGain", &kAttGain}, {L"RateGain", &kRateGain},
        {L"DragLin", &kDragLin}, {L"DragQuad", &kDragQuad}, {L"SideDamp", &kSideDamp}, {L"HoverBrake", &kHoverBrake},
        {L"SpoolUp", &kSpoolUp}, {L"SpoolDown", &kSpoolDown}, {L"RunRpm", &kRunRpm}, {L"MainRpm", &kMainRpm}, {L"TailRpm", &kTailRpm},
        {L"CenterOfMassX", &kHeliComX}, {L"RotorIdle", &kRotorIdle}, {L"CollectiveRate", &kCollRate}, {L"CyclicRate2", &kCycRate},
        {L"CyclicLag", &kCycLag}, {L"YawRate2", &kYawRate}, {L"YawLag", &kYawLag}, {L"LevelRate", &kLevelRate},
        {L"StabAssist", &kStab}, {L"VzAssist", &kVzAssist}, {L"SlingHold", &kSlingHold}, {L"SlingDamp", &kSlingDamp}, {L"FloatVolume", &kHeliFloatVol}, {L"FloatSeconds", &kHeliFloatSec}, {L"EmptyKg", &kHeliEmpty}};
    kFillCd = (float)iniNum(INI, L"General", L"CabinCandela", kFillCd);   // the old key CabinLight=20 is no longer read
    kRevKmh = iniNum(INI, L"General", L"ReverseKmh", kRevKmh); kRevAccel = iniNum(INI, L"General", L"ReverseAccel", kRevAccel);
    for (auto& e : nums) {
#ifndef FLIGHT_FRAMEWORK
        *e.v = iniNum(INI, L"Helicopter", e.k, *e.v);
#endif
        if (e.v != &kRunRpm) heliVars.push_back({e.k, e.v});
    }
#ifndef FLIGHT_FRAMEWORK
    { std::wstring c = iniGet(INI, L"Helicopter", L"Camera"); kHeliCamSet = swscanf(c.c_str(), L"%lf,%lf,%lf", &kHeliCam[0], &kHeliCam[1], &kHeliCam[2]) == 3; }
#endif
    kSpoolUp = (std::max)(kSpoolUp, 0.1); kSpoolDown = (std::max)(kSpoolDown, 0.1);
    kCycLag = (std::max)(kCycLag, 0.05); kYawLag = (std::max)(kYawLag, 0.05);
    struct { const wchar_t* s; const wchar_t* k; double* v; } gen[] = {
        {L"Water", L"SeaZ", &kSeaZ}, {L"Water", L"FloatDamp", &kFloatDamp}, {L"Water", L"FloatDrag", &kFloatDrag},
        {L"Wind", L"FromDeg", &kWindFrom}, {L"Wind", L"Speed", &kWindSpeed}, {L"Wind", L"Gust", &kGust}, {L"Wind", L"GustPeriod", &kGustPeriod},
        {L"Wind", L"Turbulence", &kTurb}, {L"General", L"HudScale", &gpanel::TEXT},
        {L"Sound", L"SynthVolume", &snd::kMaster}, {L"Sound", L"CabinVolume", &snd::kCabin}};
    for (auto& e : gen) *e.v = iniNum(INI, e.s, e.k, *e.v);
    kGustPeriod = (std::max)(kGustPeriod, 2.0);
    kHud = iniInt(INI, L"General", L"Hud", 1) != 0;
    // air3: new key names (InfoKey2 ...): the air2 build wrote N / G / V / Z / C defaults into aircraft.ini, which clash with the game
    kInfoKey = iniInt(INI, L"General", L"InfoKey2", VK_F1); kGearKey = iniInt(INI, L"General", L"GearKey4", 'K'); kFlapKey = iniInt(INI, L"General", L"FlapKey2", VK_OEM_1);
    kFlapUpKey = iniInt(INI, L"General", L"FlapUpKey", VK_OEM_7); kLevelKey = iniInt(INI, L"General", L"SelfLevelKey", 'N'); kDoorKey = iniInt(INI, L"General", L"DoorKey", VK_OEM_5);
    kSelfLevel = iniInt(INI, L"General", L"SelfLevel", 1) != 0;
#ifdef FLIGHT_FRAMEWORK
    kWheel = iniInt(INI, L"General", L"WheelThrottle", 1) != 0;
#else
    kWheel = iniInt(INI, L"General", L"WheelThrottle", 0) != 0; heliHold = readHold(L"Helicopter"); heliCabin = readCabin(L"Helicopter");
#endif
    kYawL = iniInt(INI, L"General", L"YawLeftKey3", VK_OEM_4); kYawR = iniInt(INI, L"General", L"YawRightKey3", VK_OEM_6);
    kNeedleSign = iniNum(INI, L"Instruments", L"NeedleSign", kNeedleSign); kAttCmPerDeg = iniNum(INI, L"Instruments", L"AttCmPerDeg", kAttCmPerDeg);
    kThrLeverDeg = iniNum(INI, L"Instruments", L"ThrottleLeverDeg", kThrLeverDeg);
    kSwallowKeys = iniInt(INI, L"General", L"SwallowKeys", 1) != 0; kGameThrottle = iniInt(INI, L"General", L"GameThrottle", 1) != 0;
    kBladeStrike = iniInt(INI, L"General", L"BladeStrike", 1) != 0;
    for (auto& v : heliVars) heliP.ht.push_back(*v.v);
#ifdef FLIGHT_FRAMEWORK
    for (auto& g : garages) g.x = g.y = 0;           // a garage is where a mod's file puts one
    flight::readAll(gameDir() + L"plugins\\flight");
    flight::wanted = !flight::deckSets.empty(); for (auto& p : profiles) flight::wanted |= p.box[1] > p.box[0];
#else
    // air9: the helicopter's gear (Heron: legs and doors fold as the Starliner's, the nose leg the other way)
    heliP.sec = "Helicopter"; heliP.gearTime = iniNum(INI, L"Helicopter", L"GearSeconds", 6); heliP.noseUp = iniNum(INI, L"Helicopter", L"NoseGearUpPitch", -90);
    heliP.mainUp = iniNum(INI, L"Helicopter", L"MainGearUpPitch", -90); heliP.doorOpen = iniNum(INI, L"Helicopter", L"GearDoorOpen", 95);
    heliP.gearLift = iniNum(INI, L"Helicopter", L"GearLift", 75); heliP.steerDeg = 0; heliP.emptyKg = kHeliEmpty; heliP.lights = iniGet(INI, L"Helicopter", L"Lights");
    // plane profiles: the two lab planes as defaults; any other [Section] with Match= is read when listed in [General] Planes
    std::wstring pl = iniGet(INI, L"General", L"Planes");
    if (pl.empty()) { pl = L"Cessna|Airliner"; iniSet(INI, L"General", L"Planes", pl.c_str()); }
    {
        Profile c = cessnaDefaults(), a = airlinerDefaults();
        iniSet(INI, L"Cessna", L"Match", L"plane_cessna");
        iniSet(INI, L"Airliner", L"Match", L"plane_airline");
        const std::wstring dv = iniGet(INI, L"General", L"DefaultsVersion");
        if (dv != L"11") {   // earlier builds wrote their defaults into aircraft.ini; renew once what changed since
            if (dv != L"7" && dv != L"8") { iniSet(INI, L"Cessna", L"FloatVolume", L"2", true); iniSet(INI, L"Airliner", L"FloatVolume", L"22", true); iniSet(INI, L"Airliner", L"GameDragAir", L"1", true); }
            if (dv != L"9") iniSet(INI, L"Cessna", L"EngineUp", L"0.8", true), iniSet(INI, L"Cessna", L"EngineDown", L"1", true), iniSet(INI, L"Airliner", L"EngineUp", L"2", true), iniSet(INI, L"Airliner", L"EngineDown", L"2.5", true);
            iniSet(INI, L"Cessna", L"PitchRate", L"32", true); iniSet(INI, L"Cessna", L"RollRate", L"60", true);   // air12: loops and rolls
            iniSet(INI, L"Airliner", L"PitchRate", L"20", true); iniSet(INI, L"Airliner", L"RollRate", L"34", true); iniSet(INI, L"Airliner", L"SideK", L"0.7", true);
            iniSet(INI, L"Cessna", L"StallDrop", L"0.45", true); iniSet(INI, L"Airliner", L"StallDrop", L"0.45", true);
            iniSet(INI, L"General", L"DefaultsVersion", L"11", true);
            MT_LOG("aircraft.ini: defaults renewed (air18: calmer rates)");
        }
        std::string cs;
        for (wchar_t ch : pl + L"|") {
            if (ch != L'|') { if (ch != L' ') cs += (char)ch; continue; }
            if (cs.empty()) continue;
            Profile p = cs == "Cessna" ? c : cs == "Airliner" ? a : Profile{};
            p.sec = cs; readProfile(p); { const std::wstring ws(cs.begin(), cs.end()); planeHold[cs] = readHold(ws.c_str()); planeCabin[cs] = readCabin(ws.c_str()); }
            if (!p.match.empty()) profiles.push_back(p);
            cs.clear();
        }
    }
#endif
    const bool ok = cVeh && cPrim && fRoot && fIsSim && oSimRet >= 0 && fImpulse && pImp >= 0 && pImpVel >= 0 && fAngImp && pAng >= 0 && pAngVel >= 0
                    && fAngVel && pAngVelRet >= 0 && fMass && pMassRet >= 0 && fVel && fFwd && fUp && fRight && fFrame && off(fFrame, "ReturnValue") >= 0 && sysCDO;
    if (!ok) { MT_LOG("FAILED: an engine function or field was not found -- no aircraft (sim %d imp %d/%d ang %d/%d angvel %d mass %d)", oSimRet, pImp, pImpVel, pAng, pAngVel, pAngVelRet, pMassRet); return 0; }
    MT_LOG("aircraft ready: helicopter words %zu, plane profiles %zu, rpm field %s, parts %s, ground trace %s, wind %.0f m/s from %.0f, HUD %s",
           words.size(), profiles.size(), oRpm >= 0 ? "found" : "NOT FOUND", pRot >= 0 ? "moved" : "NOT moved", fTrace && hImp >= 0 ? "yes" : "NO",
           kWindSpeed, kWindFrom, kHud ? "on" : "off");
    hookPedals(); hookHold();
    findJump();
#ifndef FLIGHT_FRAMEWORK
    for (auto& g : garages) for (auto& e : {std::pair<const wchar_t*, double*>{L"X", &g.x}, {L"Y", &g.y}, {L"Z", &g.z}, {L"Yaw", &g.yaw}, {L"ExtX", &g.ex}, {L"ExtY", &g.ey}, {L"ExtZ", &g.ez}}) *e.second = iniNum(INI, g.sec, e.first, *e.second);
#endif
    if (iniInt(INI, L"General", L"Garages", 1) && (garages[0].x != 0 || garages[1].x != 0)) towOn = garagerule::install();
    CloseHandle(CreateThread(nullptr, 0, snd::run, nullptr, 0, nullptr));
    static const char* d[] = {"ReceiveDrawHUD"};
    if (!api->watch_functions(d, 1, hudui::onDrawHUD, nullptr)) MT_LOG("instruments: could not watch the HUD draw (rotors turn on the tick only)");
    for (int beat = 0;; beat++) {
        if (api->stopping()) return 0;
        if (beat % 125 == 0) { scan(); cockpit::prewarm(); }
        if (api->game_thread_ready() && !InterlockedCompareExchange(&queued, 1, 0)) api->run_on_game_thread(tick, nullptr);
        Sleep(8);
    }
}

// ---- air9: the plane flown offline with planeCore, 60 frames a second, 1 g, no wind ----
#ifdef HELI_SELFTEST
struct SimState { V vel, f{1, 0, 0}, r{0, 1, 0}, u{0, 0, 1}, om; double z = 100000, t = 0, el = 0, ai = 0, ru = 0, turned = 0, rolled = 0, snap = 0, maxG = 0, minG = 9; bool bad = false; PlaneOut o; double d[2] = {0, 0}, e[2] = {0, 0}; V load, twist; bool feel = false; Sling sl; };   // load, twist: what a loose load does to it (cm/s^2; rad/s^2 nose up in y, roll right in x)
struct SimCmd { double elev = 0, ail = 0, power = 0, rud = 0, flap = 0, gear = 0; };
template <class C> static void simulate(const Profile& P, SimState& s, double secs, C cmd, FILE* csv = nullptr, const char* tag = "") {
    const double dt = 1.0 / 60;
    for (double t0 = s.t; s.t < t0 + secs; s.t += dt) {
        const SimCmd c = cmd(s.t - t0, s);
        stick(P, s.d, s.e, c.ail, c.elev, 1, dt); s.ai = s.e[0]; s.el = s.e[1]; s.ru += (c.rud - s.ru) * (1 - exp(-dt / P.ctlLag));
        PlaneIn I; I.va = I.vel = s.vel; I.f = s.f; I.r = s.r; I.u = s.u; I.elev = s.el; I.ail = s.ai; I.rud = s.ru; I.power = c.power; I.flap = c.flap; I.gear = c.gear; I.t = s.t;
        Feel F; if (s.feel) { F = loadFeel(s.sl, s.vel, s.om, dt, 3); I.pull = F.pull; }
        s.o = planeCore(P, I);
        const V dv = s.o.acc * dt, dw = planeTurn(s.o, s.f, s.r, s.u, s.om, dt) + F.turn;
        s.sl.om0 = s.om; s.sl.dw0 = dw; s.sl.v0 = s.vel; s.sl.dv0 = dv;
        s.vel = s.vel + dv + (s.load + V{0, 0, -G}) * dt;
        s.om = s.om + dw + (s.r * -s.twist.y + s.f * -s.twist.x) * dt;
        const V f0 = s.f, u0 = s.u;
        s.f = unit(s.f + cross(s.om, s.f) * dt); s.r = s.r + cross(s.om, s.r) * dt; s.r = unit(s.r - s.f * dot(s.r, s.f)); s.u = cross(s.f, s.r);
        s.turned -= dot(s.om, s.r) * dt / D2R; s.rolled -= dot(s.om, s.f) * dt / D2R;     // degrees pitched up / rolled right, never wrapped
        s.snap = (std::max)(s.snap, (std::max)(len(s.f - f0), len(s.u - u0)) / D2R);      // the largest turn in one frame, degrees
        s.maxG = (std::max)(s.maxG, s.o.gload); s.minG = (std::min)(s.minG, s.o.gload);
        s.bad |= !finite3(s.vel) || !finite3(s.f) || !finite3(s.r) || !finite3(s.om);
        s.z += s.vel.z * dt;
        if (csv && fmod(s.t, 0.1) < dt) fprintf(csv, "%s,%.2f,%.1f,%.1f,%.2f,%.1f,%.1f,%.1f,%d,%.1f,%.1f,%.2f\n", tag, s.t, s.o.ias * 0.036, s.z / 100, s.vel.z / 100, s.o.pitch, s.o.aoa, s.o.bank, s.o.stall, s.turned, s.rolled, s.o.gload);
    }
}
static SimState cruiseStart(double kmh) { SimState s; s.vel = V{kmh / 0.036, 0, 0}; return s; }
// air10: the helicopter with a cage on a side winch: the game's rope (a spring of K 100 /s^2 on the load's mass, nearly undamped),
// a rigid body with the airframe's inertia, the plugin's own lift / drag / turn code
struct SlingRun { double bank = 0, pitch = 0, swing = 0, endSwing = 0, alt = 0, coll = 0, vz = 0; };
template <class C> static SlingRun sling(const char* tag, double M, double L, bool observer, double swing0, double secs, C cmd, FILE* csv) {
    const double dt = 1.0 / 60, rope = 800, damp = observer ? kSlingDamp : 0; const int SUB = 8;
    const V in{M * (250 * 250 + 300 * 300) / 12, M * (1200 * 1200 + 300 * 300) / 12, M * (1200 * 1200 + 250 * 250) / 12};   // about f, r, u, kg cm^2
    const V hook{90, -205, 270};                                                    // the left winch from the mass centre (cm)
    V p{0, 0, 10000}, v, f{1, 0, 0}, r{0, 1, 0}, u{0, 0, 1}, om, rc; Sling s; SlingRun o;
    V lp = p + hook + V{rope * sin(swing0 * D2R), 0, -rope * cos(swing0 * D2R)}, lv;
    for (double t = 0; t < secs; t += dt) {
        HeliIn I = cmd(t); I.dt = dt; I.aMax = kLiftMax * G; I.vel = I.va = v; I.f = f; I.r = r; I.u = u; I.om = om;
        V turn{}; if (observer) { turn = slingObserve(s, v, om, dt); I.pull = s.pull; }
        const V dv = u * (heliLift(I) * dt) + heliDrag(I), dw = heliTurn(I, rc) + turn;
        s.om0 = om; s.dw0 = dw; s.v0 = v; s.dv0 = dv;
        v = v + dv; om = om + dw; lv = lv + (v - lv) * (damp * dt);
        for (int k = 0; k < SUB; k++) {
            const double h = dt / SUB; const V arm = f * hook.x + r * hook.y + u * hook.z, d = lp - (p + arm); const double ln = len(d), st = (std::max)(0.0, ln - rope);
            const V n = d * (1 / (std::max)(ln, 1.0)); const double rel = dot(lv - (v + cross(om, arm)), n);
            const V F = n * (st > 0 ? (std::max)(0.0, L * (100 * st + 1.0 * rel)) : 0);     // on the helicopter, kg cm/s^2
            const V T = cross(arm, F);
            v = v + (F * (1 / M) + V{0, 0, -G}) * h; lv = lv + (F * (-1 / L) + V{0, 0, -G}) * h;
            om = om + (f * (dot(T, f) / in.x) + r * (dot(T, r) / in.y) + u * (dot(T, u) / in.z)) * h;
            p = p + v * h; lp = lp + lv * h;
            f = unit(f + cross(om, f) * h); r = r + cross(om, r) * h; r = unit(r - f * dot(r, f)); u = cross(f, r);
        }
        const V d = lp - (p + f * hook.x + r * hook.y + u * hook.z); const double sw = acos(clampd(-d.z / (std::max)(len(d), 1.0), -1, 1)) / D2R;
        if (t > 1) { o.bank = (std::max)(o.bank, fabs(bankOf(r, u))); o.pitch = (std::max)(o.pitch, fabs(pitchOf(f))); o.swing = (std::max)(o.swing, sw); }
        if (t > secs - 5) o.endSwing = (std::max)(o.endSwing, sw);
        if (csv && fmod(t, 0.1) < dt) fprintf(csv, "%s,%.2f,%.1f,%.1f,%.1f,%.2f,%.1f,%.1f\n", tag, t, bankOf(r, u), pitchOf(f), sw, v.z / 100, p.z / 100, len(V{v.x, v.y, 0}) * 0.036);
    }
    o.alt = p.z / 100 - 100; o.vz = v.z / 100;
    printf("sling %-34s bank <= %5.1f, pitch <= %5.1f, swing <= %5.1f (last 5 s %4.1f), height %+.0f m, vz %+.1f m/s\n", tag, o.bank, o.pitch, o.swing, o.endSwing, o.alt, o.vz);
    return o;
}
static int slingTest(const char* csvPath) {
    FILE* csv = csvPath ? fopen((std::string(csvPath) + ".sling.csv").c_str(), "w") : nullptr;
    if (csv) fprintf(csv, "run,t,bank,pitch,swing,vz,alt,kmh\n");
    const double hov = 1 / kLiftMax;
    auto hover = [&](double) { HeliIn i; i.coll = hov; return i; };
    auto dash = [&](double t) { HeliIn i; i.coll = 0.72; i.fwd = t < 1.0 ? 1 : t > 14 && t < 14.8 ? -1 : t > 2.5 && t < 14 && fmod(t, 2.2) < 0.4 ? 1 : 0; return i; };
    auto climb = [&](double) { HeliIn i; i.coll = 1; i.assist = false; return i; };
    sling("before: 9.7 t, 1.2 t, hover", 9700, 1200, false, 0, 30, hover, csv);
    sling("before: 9.7 t, 1.2 t, swing 25 deg", 9700, 1200, false, 25, 30, hover, csv);
    const double M = 7060, cage = 700, full = 1340;   // 5.5 t body + the base truck's hidden parts, fuel and pilot (1.56 t in the log)
    const SlingRun a = sling("empty cage 0.7 t, hover", M, cage, true, 0, 30, hover, csv), b = sling("8 people 1.34 t, hover", M, full, true, 0, 30, hover, csv),
                   c = sling("8 people, swing 25 deg", M, full, true, 25, 30, hover, csv), d = sling("8 people, forward flight and stop", M, full, true, 0, 35, dash, csv),
                   e = sling("3.5 t, hover", M, 3500, true, 0, 30, hover, csv), g = sling("3.5 t, full collective", M, 3500, true, 0, 10, climb, csv);
    if (csv) fclose(csv);
    for (auto* x : {&a, &b, &e}) if (x->bank > 6 || x->pitch > 6 || fabs(x->alt) > 15) return 30;
    if (c.bank > 8 || c.pitch > 8 || c.endSwing > 6) return 31;
    if (d.bank > 10 || d.pitch > 40 || d.endSwing > 8) return 32;
    if (g.vz < 0.5) return 33;
    return 0;
}
static int flightTest(const char* csvPath, const std::vector<Profile>& ps) {
    FILE* csv = csvPath ? fopen(csvPath, "w") : nullptr;
    if (csv) fprintf(csv, "run,t,kmh,alt,vz,pitch,aoa,bank,stall,turned,rolled,g\n");
    for (auto& P : ps) {
        const std::string n = P.sec; int bad = 0;
        auto need = [&](bool ok, const char* what) { if (!ok) { printf("  %s: FAILED %s\n", n.c_str(), what); bad++; } };
        auto sane = [&](const SimState& x, const char* what) { if (x.bad || x.snap > 4) { printf("  %s: %s: %s, largest turn in a frame %.1f deg\n", n.c_str(), what, x.bad ? "NOT A NUMBER" : "snapped", x.snap); bad++; } };
        auto tag = [&](const char* t) { static std::string b; b = n + " " + t; return b.c_str(); };
        const auto hands = [](double p) { return [p](double, SimState&) { SimCmd c; c.power = p; return c; }; };
        const auto roll = [&](SimState& q, double to) { const double e = wrap180(to - q.o.bank); return clampd(e / (P.rollRate * (0.1 + P.ctlLag + P.inertia)), -1, 1); };   // a pilot who lets go in time
        SimState s = cruiseStart(P.vs * 1.6); s.vel.z = -300;
        simulate(P, s, 60, hands(0.6), csv, tag("hands off 60%"));
        const double cruise = s.o.ias * 0.036, z0 = s.z;
        simulate(P, s, 20, hands(0.6));
        printf("%s: hands off at 60%% power -> %.0f km/h (%.1f x stall), vz %.2f m/s, pitch %.1f, altitude change in 20 s %.1f m\n", n.c_str(), cruise, cruise / P.vs, s.vel.z / 100, s.o.pitch, (s.z - z0) / 100);
        need(fabs(s.vel.z) < 50 && fabs(s.z - z0) < 500, "level hands off"); need(cruise > 1.7 * P.vs && cruise < 3 * P.vs, "cruise speed");
        for (int on = 0; on < 2; on++) {   // air18: a loose load on the floor, a quarter of its weight and behind the middle (it lifts the nose)
            SimState l = cruiseStart(P.vs * 2); l.load = V{0, 0, -0.25 * G}; l.twist = V{0.05, 0.8, 0}; l.feel = on != 0; simulate(P, l, 60, hands(1)); const double za = l.z; simulate(P, l, 20, hands(1));
            printf("%s: a loose load of a quarter of its weight, aft, full power, hands off: vz %.2f m/s, pitch %.1f, bank %.1f, %+.0f m in 20 s%s\n", n.c_str(), l.vel.z / 100, l.o.pitch, l.o.bank, (l.z - za) / 100, on ? "" : " (as air17 flew it)");
            if (on) need(fabs(l.vel.z) < 60 && fabs(l.o.bank) < 3, "level with a loose load"), sane(l, "loose load");
        }
        { SimState q = s; double t90 = 0, stop = 0; const double b0 = q.rolled; simulate(P, q, 2.5, [&](double t, SimState& x) { if (!t90 && -dot(x.om, x.f) / D2R > 0.9 * P.rollRate) t90 = t; SimCmd e; e.power = 0.6; e.ail = 1; return e; }); const double b1 = q.rolled;
          simulate(P, q, 4, [&](double t, SimState& x) { if (!stop && -dot(x.om, x.f) / D2R < 0.1 * P.rollRate) stop = t; SimCmd e; e.power = 0.6; return e; });
          printf("%s: D held: %.0f deg/s of roll after %.1f s, %.0f deg in 2.5 s, stops %.1f s after the key\n", n.c_str(), P.rollRate, t90, b1 - b0, stop); }
        SimState full = cruiseStart(P.vs * 2); simulate(P, full, 120, hands(1));
        printf("%s: full power %.0f km/h\n", n.c_str(), full.o.ias * 0.036); need(full.o.ias * 0.036 < 4 * P.vs, "top speed");
        SimState g = s; const double v0 = g.o.ias; bool stalled = false;
        simulate(P, g, 4, hands(0), csv, tag("engine off"));
        const double v4 = g.o.ias;
        simulate(P, g, 40, [&](double, SimState& q) { stalled |= q.o.stall; return SimCmd{}; }, csv, tag("engine off"));
        const double gz = g.z; double dist = 0;
        simulate(P, g, 30, [&](double, SimState& q) { stalled |= q.o.stall; dist += len(V{q.vel.x, q.vel.y, 0}) / 60; return SimCmd{}; }, csv, tag("engine off"));
        printf("%s: engine off, %.0f -> %.0f km/h in 4 s, then glides at %.0f km/h, %.1f m/s down, glide ratio %.1f%s\n", n.c_str(), v0 * 0.036, v4 * 0.036, g.o.ias * 0.036, g.vel.z / 100, dist / (gz - g.z), stalled ? ", STALLED" : "");
        need(v4 > 0.85 * v0, "keeps its momentum"); need(!stalled && g.o.ias * 0.036 > 1.1 * P.vs, "no stall hands off"); need(dist / (gz - g.z) > 7 && dist / (gz - g.z) < 13, "glide ratio");
#ifndef FLIGHT_FRAMEWORK
        {   // the harness's test pilot: from 5 km out and off to one side onto the runway, taps every 0.15 s as in the game
            SimState q = cruiseStart(P.vs * 1.8); q.z = (kDeckAlt + 250) * 100; Pilot a; a.mode = AP_LAND; a.thr = 0.6; double px = -500000, py = 60000, lastZ = 0, side = 0, at = 0, kmh = 0; bool hit = false;
            simulate(P, q, 240, [&](double t, SimState& z) { SimCmd e; px += z.vel.x / 60; py += z.vel.y / 60; const double alt = z.z / 100; if (!hit && alt <= kDeckAlt) hit = true, lastZ = z.vel.z / 100, side = py / 100, at = px / 100, kmh = z.o.ias * 0.036;
                 if (hit) return e; const Sticks s = pilot(a, P, V{px, py, 0}, z.vel, z.f, z.o.ias * 0.036, z.o.bank, alt, false, 1, 1.0 / 60); const double ph = fmod(t, 0.15) / 0.15;
                const auto tap = [&](double v) { return fabs(v) > 0.03 && ph < fabs(v) ? (v > 0 ? 1.0 : -1.0) : 0.0; }; e.ail = tap(s.ail); e.elev = tap(s.elev); e.power = clampd((a.thr - P.idle) / (1 - P.idle), 0, 1); e.flap = 1; e.gear = 1; return e; });
            printf("%s: test pilot: down %.0f m past the runway's beginning, %.1f m off its middle, %.0f km/h, vz %.1f m/s\n", n.c_str(), at, side, kmh, lastZ);
            need(hit && at > 0 && at < 600 && fabs(side) < 8 && lastZ > -3 && kmh < 1.5 * P.vs, "test pilot's landing"); }
#endif
        // ---- every way up (27 Dec) ----
        SimState c = full; const double cz = c.z, v1 = c.o.ias; double top = c.z, vmin = 1e9, tl = 0;    // S held: a whole loop
        simulate(P, c, 60, [&](double t, SimState& q) { SimCmd e; e.power = 1; e.elev = q.turned < 345 ? 1 : 0; if (q.turned < 345) tl = t, vmin = (std::min)(vmin, q.o.ias); top = (std::max)(top, q.z); return e; }, csv, tag("loop"));
        printf("%s: S held at full power: %.0f deg of pitch, the loop in %.0f s, %.0f m high, %.0f -> %.0f km/h over the top, at most %.1f g; afterwards vz %.1f m/s, bank %.0f\n", n.c_str(), c.turned, tl, (top - cz) / 100, v1 * 0.036, vmin * 0.036, c.maxG, c.vel.z / 100, c.o.bank);
        need(c.turned > 340 && c.turned < 420 && c.f.x > 0.5 && c.u.z > 0.8, "loop"); sane(c, "loop");
        SimState d = s; const double dz = d.z; double tr = 0;                                               // D held: two rolls
        simulate(P, d, 40, [&](double t, SimState& q) { SimCmd e; e.power = 0.8; e.ail = q.rolled < 700 ? 1 : 0; if (q.rolled < 690) tr = t; return e; }, csv, tag("roll"));
        printf("%s: D held: %.0f deg of roll, two rolls in %.1f s, height %+.0f m\n", n.c_str(), d.rolled, tr, (d.z - dz) / 100);
        need(d.rolled > 690 && tr < 30, "roll"); sane(d, "roll");
        SimState v = full; simulate(P, v, 12, [&](double, SimState& q) { SimCmd e; e.power = 1; e.ail = q.rolled < 90 ? 1 : roll(q, 180); return e; }, csv, tag("inverted"));   // onto its back, then hands off
        const double iz = v.z; double zmax = 0; simulate(P, v, 30, [&](double, SimState& q) { zmax = (std::max)(zmax, fabs(q.z - iz)); SimCmd e; e.power = 1; return e; }, csv, tag("inverted"));
        printf("%s: upside down, hands off: 30 s later up.z %.2f, %.0f km/h, height %+.0f m, %.1f g\n", n.c_str(), v.u.z, v.o.ias * 0.036, (v.z - iz) / 100, v.o.gload);
        need(v.u.z < -0.9 && zmax < 38000, "inverted"); sane(v, "inverted");
        SimState h = full; const double hz = h.z; int ph = 0; double th = 0;                              // half a loop up, half a roll: about face
        simulate(P, h, 60, [&](double t, SimState& q) { SimCmd e; e.power = 1; if (!ph && q.turned > 165) ph = 1; if (ph == 1 && q.u.z > 0 && fabs(q.o.bank) < 5) ph = 2, th = t; e.elev = ph ? 0 : 1; e.ail = ph ? roll(q, 0) : 0; return e; }, csv, tag("half loop"));
        printf("%s: half loop and half roll: turned about in %.0f s (nose %.2f back the way it came), height %+.0f m, up.z %.2f\n", n.c_str(), th, -h.f.x, (h.z - hz) / 100, h.u.z);
        need(ph == 2 && h.f.x < -0.9 && h.u.z > 0.9, "180 by a half loop"); sane(h, "half loop");
        SimState x = s; const double xz = x.z; ph = 0;                                                     // split-S: half a roll, half a loop down
        simulate(P, x, 60, [&](double, SimState& q) { SimCmd e; e.power = 0.3; if (!ph && fabs(wrap180(q.o.bank - 180)) < 4) ph = 1, q.turned = 0; if (ph == 1 && q.turned > 165) ph = 2; e.ail = ph == 2 ? roll(q, 0) : ph ? 0 : q.rolled < 90 ? 1 : roll(q, 180); e.elev = ph == 1 ? 1 : 0; return e; }, csv, tag("split S"));
        printf("%s: split S: height %+.0f m, nose %.2f back, up.z %.2f, at most %.0f g\n", n.c_str(), (x.z - xz) / 100, -x.f.x, x.u.z, x.maxG); need(ph == 2 && x.f.x < -0.7 && x.u.z > 0.8, "split S"); sane(x, "split S");
        SimState e2 = full; const double ez = e2.z;                                                         // knife edge with top rudder
        simulate(P, e2, 20, [&](double, SimState& q) { SimCmd e; e.power = 1; e.ail = roll(q, 85); e.rud = q.o.bank > 60 ? -1 : 0; return e; }, csv, tag("knife edge"));
        printf("%s: on its side with rudder, 20 s: bank %.0f, height %+.0f m, slip %.0f\n", n.c_str(), e2.o.bank, (e2.z - ez) / 100, e2.o.slip); need(e2.r.z < -0.6, "knife edge"); sane(e2, "knife edge");
        SimState tsl; tsl.f = V{0, 0, 1}; tsl.u = V{-1, 0, 0}; tsl.vel = V{0, 0, 1500}; double back = 0; ph = 0; th = 0;   // straight up, no power: slides back, flops over, flies again
        simulate(P, tsl, 40, [&](double t, SimState& q) { back = (std::min)(back, dot(q.vel, q.f)); if (q.o.ias > 0.036 && q.f.z < -0.2 && fabs(q.o.aoa) < P.aStall && q.o.ias * 0.036 > P.vs) { if (!ph) th = t; ph = 1; } SimCmd e; e.elev = ph && q.f.z < -0.05 ? 0.6 : 0; e.power = ph ? 0.6 : 0; return e; }, csv, tag("tail slide"));
        printf("%s: tail slide: %.0f km/h backwards, flying again after %.0f s, %.0f m lower at the end, nose %.0f deg, aoa %.0f, bank %.0f\n", n.c_str(), -back * 0.036, th, (100000 - tsl.z) / 100, tsl.o.pitch, tsl.o.aoa, tsl.o.bank);
        need(ph && back < -200 && !tsl.o.stall && tsl.o.ias * 0.036 > P.vs, "tail slide"); sane(tsl, "tail slide");
        SimState w = full; ph = 0; th = 0; double t1 = 0;                                                    // stall turn: straight up, rudder at the top
        simulate(P, w, 60, [&](double t, SimState& q) { SimCmd e; e.power = 1; if (!ph && q.turned > 90 - P.pitchRate * 0.45) ph = 1; if (ph == 1 && q.o.ias < 0.55 * P.vs / 0.036) ph = 2, t1 = t; if (ph == 2 && q.f.z < -0.8) ph = 3, th = t - t1; e.elev = ph == 1 ? clampd((90 - q.turned) / 12 + dot(q.om, q.r) / D2R / 12, -1, 1) : ph ? 0 : 1; e.rud = ph == 2 ? 1 : 0; return ph == 3 ? hands(0.3)(t, q) : e; }, csv, tag("stall turn"));
        printf("%s: stall turn: nose from up to down in %.1f s\n", n.c_str(), th); need(ph == 3 && th < 12, "stall turn"); sane(w, "stall turn");
        SimState b = s; const double bz = b.z, h0 = atan2(b.f.y, b.f.x); simulate(P, b, 20, [&](double t, SimState& q) { SimCmd e; e.power = 0.9; e.ail = t < 6 ? roll(q, 45) : 0; return e; });
        printf("%s: banked and let go: bank stays %.0f, height %+.0f m in 20 s, slip %.1f, turned %.0f deg\n", n.c_str(), b.o.bank, (b.z - bz) / 100, b.o.slip, fmod((atan2(b.f.y, b.f.x) - h0) / D2R + 360, 360));
        need(b.o.bank > 30 && b.o.bank < 65 && fabs(b.z - bz) < 6000 && fabs(b.o.slip) < 6, "turn");
        SimState y = s; double worst = 90, amax = 0; bool st = false;                                        // S held, engine idle: mushes, stalls, recovers hands off
        simulate(P, y, 20, [&](double, SimState& q) { SimCmd e; e.elev = clampd((20 - q.o.pitch) / 10, 0, 1); worst = (std::min)(worst, q.o.pitch); amax = (std::max)(amax, q.o.aoa); st |= q.o.stall; return e; }, csv, tag("S held"));
        const double low = y.z; double lost = 0;
        simulate(P, y, 30, [&](double, SimState& q) { lost = (std::max)(lost, low - q.z); SimCmd e; e.power = 0.8; return e; }, csv, tag("S held"));
        printf("%s: S held, engine idle: aoa up to %.0f, %s, lowest pitch %.0f; released with power: vz %.1f, bank %.0f, %.0f m lost\n", n.c_str(), amax, st ? "stalls" : "mushes", worst, y.vel.z / 100, y.o.bank, lost / 100);
        need(st && amax < 28, "gentle stall"); need(!y.o.stall && y.o.ias * 0.036 > P.vs, "recovery"); sane(y, "stall");
        SimState m = s; unsigned rnd = 7; SimCmd rc; double nx = 0, fast = 0, spin = 0;                       // two hours of a child at the stick
        simulate(P, m, 7200, [&](double t, SimState& q) { if (t > nx) { auto rr = [&] { rnd = rnd * 1103515245 + 12345; return (int)((rnd >> 16) % 3) - 1; }; rc.elev = rr(); rc.ail = rr(); rc.rud = rr(); rc.power = (rr() + 1) / 2.0; nx = t + 0.7 + (rr() + 1); } fast = (std::max)(fast, q.o.ias); spin = (std::max)(spin, len(q.om) / D2R); return rc; });
        printf("%s: 2 h of random stick: fastest %.0f km/h, fastest turn %.0f deg/s, %.1f..%.1f g, largest turn in a frame %.1f deg\n", n.c_str(), fast * 0.036, spin, m.minG, m.maxG, m.snap);
        need(!m.bad && fast * 0.036 < 9 * P.vs && spin < 220, "random stick"); sane(m, "random stick");
        if (bad) return 40 + (int)(&P - ps.data());
    }
    if (csv) fclose(csv);
    return 0;
}
#include "flight_test.hpp"
static int waterTest() {
    struct { const char* n; double m, secs; Band b; } c[] = {{"Skylark", 2735, cessnaDefaults().floatSec, {86, 255}}, {"Starliner", 15535, airlinerDefaults().floatSec, {140, 540}}, {"Freighter with 8 t", 23535, airlinerDefaults().floatSec, {140, 540}}, {"Heron", 7135, 12, {80, 370}}};
    for (auto& a : c) {   // dropped in at 60 m/s, 20 deg down: stops, then floats or goes down slowly
        V loc{0, 0, 300}, v{5600, 0, -2050}, om{0.5, 0.3, 0.2}; const V f{1, 0, 0}, u{0, 0, 1}; const double dt = 1.0 / 60; double amax = 0, t5 = 0, wet = 0, up = 0, z15 = 0;
        for (double t = 0; t < 60; t += dt) {
            const double sub = subOf(a.b, loc, u, 0); if (sub > 0.05) { if (wet == 0 && len(v) > 1500) wet = 0.5 * a.secs; wet += dt; if (wet < a.secs) up = t; }
            const WaterOut w = waterForces(floodVol(a.m, wet, a.secs), a.m, sub, v, f, u, om, dt, 1, wet > a.secs ? 0.6 : 1);
            amax = (std::max)(amax, len(w.dv) / dt); v = v + w.dv + V{0, 0, -G * dt}; om = om + w.dw; loc = loc + v * dt;
            if (t <= up) z15 = loc.z;
            if (!t5 && len(V{v.x, v.y, 0}) < 500) t5 = t;
        }
        printf("%s in the water: under 5 m/s after %.1f s, at most %.1f g, afloat %.0f s, then %.1f m/s down, %.0f m deep after a minute\n", a.n, t5, amax / G, up, -v.z / 100, -loc.z / 100);
        if (amax > 8 * G || !t5 || t5 > 15 || !std::isfinite(v.z)) return 60;
        if (up < 4 || up > 25 || z15 < -(a.b.z1 + 100) || v.z > -300 || v.z < -900) return 61;
    }
    Profile P = cessnaDefaults(); PlaneIn I; I.va = I.vel = V{4000, 0, -500}; I.f = V{1, 0, 0}; I.r = V{0, 1, 0}; I.u = V{0, 0, 1}; I.sub = 0.5;
    const PlaneOut o = planeCore(P, I); if (len(o.acc) > 1 || o.resp > 0.01) return 62;                       // no lift, drag of the air or control under water
    if (fabs(lowTip(V{0, 0, 100}, V{1, 0, 0}, 95) - 5) > 1e-6 || fabs(lowTip(V{0, 0, 400}, V{0, 0, 1}, 900) - 400) > 1e-6) return 63;   // a propeller's lowest tip; a level rotor is as low as its hub
    if (int d = holdTest()) { printf("the game's stop for unloaded map: check %d\n", d); return 73; }
    if (int d = doorTest()) { printf("doors: step %d\n", d); return 68; }
    if (int d = cabinTest()) { printf("cabin, engine, wash: step %d\n", d); return 72; }
    if (int d = padTest()) { printf("ramp pad: %d\n", d); return 97; }
    if (int d = slideTest()) { printf("cargo slide: %d\n", d); return 96; }
    if (int d = setDownTest()) { printf("unloading places: %d\n", d); return 71; }
    {   // 8 t in the last metre of the cargo cabin: a nose-up pull of 0.6 rad/s2 on the parked plane; with the stand it stays under 3 deg, without it it is on its tail
        for (int on = 0; on < 2; on++) { double p = 0, w = 0, top = 0; for (int i = 0; i < 1200; i++) { w += 0.6 / 60; if (on) w += tailStand(p, w, 1.5); p = (std::max)(0.0, p + w / 60 / D2R); top = (std::max)(top, p); }
            printf("tail stand %s: nose up to %.1f deg\n", on ? "on" : "off", (std::min)(top, 90.0)); if (on ? top > 3 : top < 20) return 72; }
        if (tailStand(0.5, 0.2, 1.5) != 0) return 72;
    }
    {   // flaps: more lift and more drag at the same speed and angle, a lower stall; a load: the reverse and less push; levelling off: a banked aeroplane is left alone, its nose falls
        for (const Profile& Q : {cessnaDefaults(), airlinerDefaults()}) {
            PlaneIn F; F.f = V{1, 0, 0}; F.r = V{0, 1, 0}; F.u = V{0, 0, 1}; F.va = F.vel = V{Q.vs * 1.4 / 0.036, 0, -Q.vs * 1.4 / 0.036 * 0.05}; F.power = 0.5; const PlaneOut u0 = planeCore(Q, F); F.flap = 0.5; const PlaneOut u1 = planeCore(Q, F); F.flap = 1; const PlaneOut u2 = planeCore(Q, F);
            F.flap = 0; F.load = 1.3; const PlaneOut u3 = planeCore(Q, F);
            printf("%s at 1.4 x stall: lift %.2f / %.2f / %.2f g with flaps up / take-off / landing, drag %.3f / %.3f / %.3f g; stalls at %.0f / %.0f / %.0f km/h; 30 %% heavier: lift %.2f g, push x %.2f\n", Q.sec.c_str(), u0.lift / G, u1.lift / G, u2.lift / G, u0.drag / G, u1.drag / G, u2.drag / G, Q.vs, Q.vs * 0.88, Q.vs * 0.76, u3.lift / G, u3.thrust / u0.thrust);
            if (!(u1.lift > 1.2 * u0.lift && u2.lift > 1.5 * u0.lift && u1.drag > 1.2 * u0.drag && u2.drag > 1.5 * u1.drag && u3.lift < 0.8 * u0.lift && u3.thrust < 0.8 * u0.thrust)) return 69;
            F.load = 1; F.va = F.vel = V{Q.vs * 1.6 / 0.036, 0, 0}; const double b = 4 * D2R, c = 50 * D2R; F.r = V{0, cos(b), -sin(b)}; F.u = V{0, sin(b), cos(b)}; const double on = planeCore(Q, F).rr; F.manual = true; const double offr = planeCore(Q, F).rr;
            F.r = V{0, cos(c), -sin(c)}; F.u = V{0, sin(c), cos(c)}; const double man = planeCore(Q, F).pr; F.manual = false; const double aut = planeCore(Q, F).pr;
            if (!(on < -0.5 && offr == 0 && man < aut - 0.5)) { printf("levelling %f %f %f %f\n", on, offr, man, aut); return 70; } } }
    {   // storm: calm air changes nothing; 6 deg/s of roll beats the levelling and turns it well over; the helicopter follows its upset and the draft
        if (calmShare(V{}) != 1 || calmShare(V{8, 0, 0}) > 1e-9) return 65;
        bool st = true; const V none = upsetAt(V{}, st); if (st || len(none) != 0) return 65;             // no storm plugin in this process
        V f{1, 0, 0}, r{0, 1, 0}, u{0, 0, 1}, rc{}, om{}; const V ups{6, 0, 0};
        for (int i = 0; i < 300; i++) { HeliIn H; H.dt = 1 / 60.0; H.coll = 1 / kLiftMax; H.aMax = kLiftMax * G; H.f = f; H.r = r; H.u = u; H.om = om; H.calm = calmShare(ups);
            om = om + heliTurn(H, rc) + (f * -ups.x) * (D2R * kRateGain / 60); f = unit(f + cross(om, f) * (1 / 60.0)); r = unit(r + cross(om, r) * (1 / 60.0)); u = cross(f, r); }
        printf("storm: 5 s of 6 deg/s roll leaves the helicopter at %.0f deg of bank\n", bankOf(r, u)); if (bankOf(r, u) < 12) return 66;
        PlaneIn S = I; S.sub = 0; S.f = V{1, 0, 0}; S.r = V{0, 1, 0}; S.u = V{0, 0, 1}; S.va = S.vel = V{P.vs * 1.6 / 0.036, 0, -200}; S.power = 0.5; S.onGround = false; double bank = 0;
        for (int i = 0; i < 300; i++) { S.calm = calmShare(ups); const double b = bank * D2R; S.r = V{0, cos(b), -sin(b)}; S.u = V{0, sin(b), cos(b)}; bank += (planeCore(P, S).rr + ups.x) / 60; }
        printf("storm: the same leaves the plane at %.0f deg of bank\n", bank); if (bank < 12) return 67; }
    I.sub = 0; I.power = 0.75; I.asym = 0.25; if (planeCore(P, I).yr >= 0) return 64;                         // left engine out: the nose goes left
    return 0;
}
#endif

// ---- the plugin's math, checked offline (heli_main.cpp --selftest; build_heli.bat runs it) ----
static int selfTest(const char* csvPath = nullptr, const char* wavDir = nullptr, const char* dataDir = nullptr) {
    // helicopter attitude frame (unchanged from the first lab build)
    V ft{1, 0, 0}, rt{0, 1, 0};
    if (fabs(cross(ft, rt).z - 1) > 1e-9) return 1;
    double p = -20 * D2R;
    V ut = cross(V{cos(p), 0, sin(p)}, V{0, 1, 0});
    if (!(ut.x > 0.3 && ut.z > 0.9)) return 2;
    // UE rotation of a vector by angular velocity w: dv = w x v (this file's cross). The body-rate mapping used by the plane:
    V f{1, 0, 0}, r{0, 1, 0}, u{0, 0, 1};
    { double z, a; underFit(3, 1, 228, 30, &z, &a); if (fabs(z + 228 * tan(a * D2R) - 3) > 1e-6 || fabs(z + 30 * tan(a * D2R) - 1) > 1e-6 || a <= 0) return 73; }   // the Skylark's legs: nose up 3, mains up 1
    if (cross(r * -1, f).z <= 0.99) return 3;              // pitch up = w along -right: the nose rises
    if (cross(f * -1, r).z >= -0.99) return 4;              // roll right = w along -forward: the right wing goes down
    if (cross(u, f).y <= 0.99) return 5;                    // yaw right = w along +up: the nose goes to +Y (right)
    // lift direction: airflow along the nose -> lift straight up
    if (unit(cross(f, r)).z < 0.99) return 6;
    // level flight: at 2x stall speed the trim cn is 1/4, an AoA between zero lift and the stall
    Profile P;
    double q = 4, cnNeed = 1 / q, aoa = cnNeed * (P.aStall + P.a0) - P.a0;
    if (!(aoa > -P.a0 && aoa < P.aStall)) return 7;
    // the Cessna's numbers give a top speed in 180..280 km/h (drag = thrust, level, small cn)
    double vs = 85, tw = 0.45, vprop = 540, cd0 = 0.035, top = 0;
    for (double v = 50; v < 600; v += 1) { double qq = (v / vs) * (v / vs), cn = 1 / qq; if (qq * (cd0 + 0.07 * cn * cn) >= tw * (1 - v / vprop)) { top = v; break; } }
    if (top < 180 || top > 280) return 8;
    // heading: north (-Y) reads 0, east (+X) 90
    { double h0 = fmod(atan2(-1.0, 0.0) / D2R + 90 + 360, 360); if ((std::min)(h0, 360 - h0) > 1e-6) return 9; }
    if (fabs(fmod(atan2(0.0, 1.0) / D2R + 90 + 360, 360) - 90) > 1e-6) return 10;
    // wind from 270 (west) blows toward +X (east)
    double ow = kWindFrom, os_ = kWindSpeed, og = kGust, ot = kTurb; kWindFrom = 270; kWindSpeed = 5; kGust = 0; kTurb = 0;
    V w = windAt(V{}, 0); kWindFrom = ow; kWindSpeed = os_; kGust = og; kTurb = ot;
    if (!(w.x > 490 && fabs(w.y) < 1)) return 11;
    // left alone in that wind: flown by hand it is carried off, with the seat empty it comes to rest over the ground
    for (int l = 0; l < 2; l++) {
        HeliIn H; H.dt = 1 / 60.0; H.f = {1, 0, 0}; H.r = {0, 1, 0}; H.u = {0, 0, 1}; V v{300, 300, 0};
        for (int i = 0; i < 1800; i++) { H.va = heliAir(v, w, l != 0); v = v + heliDrag(H); }
        if (l ? len(v) > 5 : len(v - w) > 5) return 95;
    }
    // the airliner reaches its rotation speed (1.15 Vs = 161 km/h) inside R2's 344 m on thrust alone minus drag
    double vv = 0, x = 0;
    for (int i = 0; i < 20000 && vv < 161 / 3.6; i++) { double qq = (vv * 3.6 / 140) * (vv * 3.6 / 140); double a = 9.8 * (0.5 * (1 - vv * 3.6 / 760) - qq * (0.03 + 0.025)) - 0.3; vv += a * 0.01; x += vv * 0.01; }
    if (x > 330) return 12;
    // air2: the hover mark -- collective 1/LiftMax at full rotor lifts exactly the empty weight
    { double coll = 1 / kLiftMax, lift = coll * kLiftMax * G * 1.0 * 1.0; if (fabs(lift - G) > 1e-6) return 13; }
    // floats: 1.6 m^3 carries a 1.2 t floatplane (fully under 1.33x its weight), 0.5 m^3 does not
    if (!(1000 * 1.6 > 1200 && 1000 * 0.5 < 1200)) return 14;
    // a surface's trailing edge (local -X) goes UP for a negative pitch (UE: positive pitch raises +X)
    { double p2 = -20 * D2R; V te{-cos(p2), 0, -sin(p2)}; if (te.z <= 0) return 15; }
    // heli cyclic with no attitude limit: roll right (-forward rate) keeps turning the up vector past 90 deg
    { V up{0, 0, 1}; V w = f * (-70 * D2R); for (int i = 0; i < 300; i++) up = unit(up + cross(w, up) * 0.01); if (up.z > -0.5 && up.z < 0.99) { /* turned through */ } else if (up.z >= 0.99) return 16; }
    // air9: the horizon on the screen against the real one, for several attitudes: the drawn line must lie along the projection of
    // a level line and pass where the point at eye height straight ahead projects
    for (double pit : {-25.0, 0.0, 12.0}) for (double bk : {-60.0, -20.0, 0.0, 35.0, 80.0}) {
        const double pp = pit * D2R, bb = bk * D2R;
        const V F{cos(pp), 0, sin(pp)}, R0{0, 1, 0}, U0 = cross(F, R0), Rr = R0 * cos(bb) - U0 * sin(bb), Uu = U0 * cos(bb) + R0 * sin(bb);   // bank right: the right wing goes down
        if (fabs(pitchOf(F) - pit) > 1e-6 || fabs(bankOf(Rr, Uu) - bk) > 1e-6) return 17;
        const hudui::Horizon z = hudui::horizonOf(0, 0, 1, pitchOf(F), bankOf(Rr, Uu));
        const V level{0, 1, 0};                                                      // a level line to the pilot's right
        const double sx = dot(level, Rr), sy = -dot(level, Uu);                      // on the screen, y down
        if (fabs(sx * z.dy - sy * z.dx) > 1e-6 || sx * z.dx + sy * z.dy <= 0) return 18;
        const V down{0, 0, -1}; if (dot(down, Rr) * z.nx - dot(down, Uu) * z.ny <= 0) return 19;   // the ground's side
        const V ahead{1, 0, 0}; const double ax = dot(ahead, Rr), ay = -dot(ahead, Uu);            // level ahead: below the nose when it is up
        if (pit != 0 && ax * z.hx + ay * z.hy <= 0) return 20;
    }
    // every needle ends inside its own dial, and reaches at least 60 % of it
    for (auto& g : kGauges) { const double reach = g.reach * g.niddle * sockScale(g); printf("gauge %-13s needle %.1f cm on a %.1f cm dial\n", g.sock, reach, g.dialR); if (reach < 0.6 * g.dialR || reach > g.dialR) return 21; }
    for (double own : {6.4 /* altimeter 100 m, climb */, 4.0 /* altimeter 1000 m */, 8.04 /* heading card */}) if (own > 8.2) return 22;
#ifdef HELI_SELFTEST
    // the HUD, drawn with everything on at once: it touches none of the game's: chat + minimap (left), speedometer (right), all from a 1936 x 1048 shot
    for (int k = 0; k < 2; k++) {
        using namespace hudui; using gpanel::ext; using gpanel::rec;
        for (double& e : ext) e = &e < ext + 2 ? 1e9 : -1e9;
        hud = Hud{}; hud.kind = k ? PLANE : HELI; hud.ias = 288; hud.altSea = 1234; hud.agl = 45; hud.vs = -12.5; hud.hdg = 317; hud.pitch = 8; hud.bank = -20; hud.fuel = 0.7; hud.coll = hud.thr = 0.65; hud.spool = 1;
        hud.hasGear = true; hud.gearT = 0.4; hud.gearDown = true; hud.strike = hud.brakes = hud.slung = hud.floating = true; hud.stall = k; hud.flap = 0.5; hud.rpm = 2350; car = {0.7, 0.45, false, true, true, true, true, true}; { Craft t; t.kind = hud.kind; const Profile p = cessnaDefaults(); t.pf = &p; speedMarks(t, hud.mark); if (k && (fabs(hud.mark[2] - 228) > 3)) return 23; }   // the test flight below reaches 228 km/h
        hud.px = -1840000; hud.py = -1560000; infoOn = false;
        if (csvPath) rec = fopen((std::string(csvPath) + (k ? ".hud_plane.txt" : ".hud_heli.txt")).c_str(), "w");
        draw(1920, 1080);
        if (rec) { fclose(rec); rec = nullptr; }
        if (csvPath) {   // and an ordinary moment in the air, for the picture
            const Hud keep = hud; const gpanel::Readings kc = car; double box0[4]; memcpy(box0, ext, sizeof ext);
            hud.strike = hud.brakes = hud.slung = hud.floating = hud.stall = false; hud.engine = true; hud.ias = k ? 196 : 212; hud.vs = 1.8; hud.agl = 412; hud.gearT = k ? 0 : 1; hud.flap = 0; hud.bank = 8; hud.pitch = 4; hud.landed = false; car = {0.7, 0.45};
            rec = fopen((std::string(csvPath) + (k ? ".air_plane.txt" : ".air_heli.txt")).c_str(), "w"); draw(1920, 1080); if (rec) fclose(rec); rec = nullptr;
            hud = keep; car = kc; memcpy(ext, box0, sizeof ext);
        }
        infoOn = true;
        if (csvPath) { double keep[4]; memcpy(keep, ext, sizeof ext); rec = fopen((std::string(csvPath) + (k ? ".keys_plane.txt" : ".keys_heli.txt")).c_str(), "w"); controls(); if (rec) fclose(rec); rec = nullptr; memcpy(ext, keep, sizeof ext); }
        printf("HUD %s: x %.0f..%.0f, y %.0f..%.0f of 1920 x 1080\n", k ? "plane" : "helicopter", ext[0], ext[2], ext[1], ext[3]);
        const double other[][4] = {{0, 480, 660, 1080}, {1480, 480, 1920, 1080}};
        for (auto& b : other) if (ext[0] < b[2] && b[0] < ext[2] && ext[1] < b[3] && b[1] < ext[3]) return 23;
        if (ext[1] < 700 || ext[3] > 1070) return 23;
        { using namespace gpanel; const Dial d = scale("", 246); if (d.step != 50 || d.hi != 250 || dialDeg(d, 0) != 135 || dialDeg(d, 125) != 270 || dialDeg(d, 999) != 405) return 23; }
    }
    hud = Hud{};
#endif
    for (int g = 0; g < 2; g++) for (int k = 0; k < 3; k++) for (int l = 0; l < 2; l++) { bool d = !g; double fl = -1; if (!readLevers(leversOf(g, k * 0.5) + 6 * l, d, fl) || d != (bool)g || fl != k * 0.5) return 72; }
    { bool d = true; double fl = 0.5; for (int c : {-1, 0, 3, kLevers + 12}) if (readLevers(c, d, fl) || !d || fl != 0.5) return 72; }
    if (cabinCd(6, 0) != 6 || cabinCd(6, 50000) != 206 || cabinCd(6, 60000) > 250) return 72;
    // air27: the log of 29 Dec 02:59:21 (1.09 g of lift, tilted to 0.82, 83 km/h, freight 50 cm over the origin taken for the ground): it must fly on, and one that "landed" in the air must wake up
    if (settling(1.09 * 0.82 * G, 50, false, 62, 2300) || !settling(0.4 * G, 5, false, 10, 20) || !settling(0.4 * G, 1e6, true, 10, 20) || settling(0.4 * G, 400, false, 10, 20) || !offGround(14000, false, -300) || offGround(14000, true, -300) || offGround(20, false, -300) || offGround(1e6, false, 0)) return 74;
    if (!aboard(true, false, 50) || !aboard(true, false, -300) || !aboard(false, true, 90) || aboard(false, true, -5) || aboard(false, false, 90)) return 74;   // freight, a car in the hold / a ship's deck, the ground
    for (int s = 0; s < 2; s++) { double q[4]; sideAim(s, q); const V d{1 - 2 * (q[1] * q[1] + q[2] * q[2]), 2 * (q[0] * q[1] + q[2] * q[3]), 2 * (q[0] * q[2] - q[1] * q[3])}; if (fabs(d.x) > 1e-9 || (d.y > 0) != (bool)s || fabs(d.z + sin(kSideDown * D2R)) > 1e-9) return 75; }   // out and down
    for (double t = 0; t < 3.2; t += 0.01) { const double a = sideBeat(t, false), b = sideBeat(t, true); if ((std::min)(a, b) != 0 || (std::max)(a, b) > 1) return 75; }   // never both
    if (sideBeat(0.4, false) != 1 || sideBeat(0.4, true) != 0 || sideBeat(1.2, true) != 1 || sideBeat(1.2, false) != 0) return 75;
    if (fabs(burnRate(40, 1, 1) - 40) > 1e-9 || fabs(burnRate(40, 1, 0) - 8) > 1e-9 || burnRate(40, 1.3, 1) <= 40 || fuelAfter(100, 99.9, 2) != 98 || fuelAfter(100, 90, 2) != 90 || fuelAfter(100, 400, 2) != 400 || fuelAfter(1, 1, 2) != 0) return 76;
    if (wingLoad(1) != 1 || wingLoad(2) < 1.2 || wingLoad(2) > 1.35 || !(wingLoad(1.5) < wingLoad(2))) return 73;
    // the gear: legs and doors never move at once, no leg out before the doors stand open
    for (double t = 0; t <= 1; t += 0.001) if (gearLegs(t) > 0 && gearDoors(t) < 1) return 27;
    if (gearLegs(0) != 0 || gearDoors(0) != 0 || gearLegs(1) != 1 || gearDoors(1) != 1) return 27;
    // the lever is the engine's throttle: with a flywheel that follows it, the rpm settles at 700 idle .. 2800 full
    for (double lv : {0.0, 0.5, 1.0}) { double rpm = 700; for (int i = 0; i < 1200; i++) rpm += (governor(lv, rpm, 2800) * 3000 - 0.5 * (rpm - 640)) / 60; if (fabs(rpm - (700 + 2100 * lv)) > 90) { printf("rpm %.0f at lever %.1f\n", rpm, lv); return 24; } }
    // the pedal stub, run for real on a copy of the game's code (0.7.21 exe+0x61cc49e): our values land, the flags survive for the
    // jump after it, and a vehicle that is not ours keeps its own
    {
        const unsigned char game[] = {0x53, 0x48, 0x89, 0xCB, 0x83, 0xFA, 0x05,                      // push rbx; mov rbx, rcx; cmp edx, 5
            0x8B, 0x83, 0x64, 0x0F, 0, 0, 0x89, 0x83, 0x30, 0x18, 0, 0, 0x8B, 0x83, 0x68, 0x0F, 0, 0, 0x89, 0x83, 0x34, 0x18, 0, 0, 0x8B, 0x83, 0x88, 0x0F, 0, 0, 0x89, 0x83, 0x38, 0x18, 0, 0,
            0x75, 0x07, 0xB8, 1, 0, 0, 0, 0x5B, 0xC3, 0xB8, 2, 0, 0, 0, 0x5B, 0xC3};                 // jne +7; return 1 (equal) / 2
        unsigned char* code = (unsigned char*)VirtualAlloc(nullptr, 256, MEM_COMMIT | MEM_RESERVE, PAGE_EXECUTE_READWRITE);
        memcpy(code, game, sizeof game);
        stT = 0x1830; stB = 0x1834; stH = 0x1838;
        unsigned char* st = pedalStub((uintptr_t)code + 7 + 24, (uintptr_t)code + 7 + 36);
        code[31] = 0x48; code[32] = 0xB8; memcpy(code + 33, &st, 8); code[41] = 0xFF; code[42] = 0xE0;
        static unsigned char veh[0x3000], other[0x3000];
        for (auto* b : {veh, other}) { *(float*)(b + 0xF64) = 0.1f; *(float*)(b + 0xF68) = 0.2f; *(float*)(b + 0xF88) = 1; }
        pedalsOn = true; setPedals((uintptr_t)veh, 0.7, 0, 0); pedalsOn = false;
        auto fn = (int (*)(void*, int))code;
        const int a = fn(veh, 5), b = fn(veh, 6), c = fn(other, 5);
        auto at = [](unsigned char* v, int o) { return *(float*)(v + o); };
        if (a != 1 || b != 2 || c != 1 || at(veh, 0x1830) != 0.7f || at(veh, 0x1834) != 0 || at(veh, 0x1838) != 0 || at(other, 0x1830) != 0.1f || at(other, 0x1834) != 0.2f || at(other, 0x1838) != 1) return 26;
    }
    // the throttle stub, run for real: our vehicle's lever reaches SetThrottle with the engine, another vehicle's own value too
    {
        const unsigned char game[] = {0x57, 0x53, 0x48, 0x83, 0xEC, 0x28, 0x48, 0x89, 0xCF, 0x48, 0x8B, 0x8F, 0x88, 7, 0, 0,          // push rdi, rbx; sub rsp, 28h; mov rdi, rcx; mov rcx, [rdi+788h]
            0x48, 0x8D, 0x9F, 0x64, 0x0F, 0, 0, 0xF3, 0x0F, 0x10, 0x0B, 0xE8, 0, 0, 0, 0, 0xF3, 0x0F, 0x10, 0x03, 0x48, 0x83, 0xC4, 0x28, 0x5B, 0x5F, 0xC3};   // the 16 bytes; movss xmm0, [rbx]; return
        unsigned char* code = (unsigned char*)VirtualAlloc(nullptr, 256, MEM_COMMIT | MEM_RESERVE, PAGE_EXECUTE_READWRITE);
        memcpy(code, game, sizeof game);
        static uintptr_t gotE; static float gotT;
        void (*set)(uintptr_t, float) = [](uintptr_t e, float t) { gotE = e; gotT = t; };
        fieldThr = 0xF64;
        unsigned char* st = throttleStub((uintptr_t)code + 16, (uintptr_t)set, 0x788);
        code[16] = 0x48; code[17] = 0xB8; memcpy(code + 18, &st, 8); code[26] = 0xFF; code[27] = 0xE0;
        static unsigned char veh[0x3000], other[0x3000]; const uintptr_t ea = 0x1111, eb = 0x2222;
        memcpy(veh + 0x788, &ea, 8); memcpy(other + 0x788, &eb, 8); *(float*)(veh + 0xF64) = 0.1f; *(float*)(other + 0xF64) = 0.2f;
        pedalsOn = true; setPedals((uintptr_t)veh, 0.7, 0, 0); pedalsOn = false;
        auto fn = (float (*)(void*))code;
        const float a = fn(veh); if (a != 0.7f || gotE != ea || gotT != 0.7f) return 28;
        const float b = fn(other); if (b != 0.2f || gotE != eb || gotT != 0.2f) return 28;
    }
#ifdef HELI_SELFTEST
    if (int r = typing::selfTest()) { printf("typing: line %d\n", r); return 30; }
    if (int r = garagerule::selfTest()) { printf("garage rule: check %d\n", r); return 29; }
#endif
    // the instruments through the vertical: bank jumps by 180 there, the pointer takes the short way at 540 deg/s; the ground fills the dial upside down
    { double b = 0; for (int i = 0; i < 30; i++) b = follow(b, 180, 9); if (fabs(fabs(wrap180(b)) - 180) > 1e-6 || fabs(follow(350, 10, 5) - 355) > 1e-9 || fabs(wrap180(-190) - 170) > 1e-9) return 34; }
    if (beaconBeat(0.6) < 0.99 || beaconBeat(0) > 0.01 || strobeBeat(0.02) != 1 || strobeBeat(0.18) != 1 || strobeBeat(0.6) != 0) return 35;
    // autorotation: sinking keeps the rotor up, and the collective then carries the helicopter at ~10 m/s down
    { double vz = 0, sp = 1; for (int i = 0; i < 1800; i++) { const double w = autoSpool(vz), a = kLiftMax * G * sp * sp; sp = w > sp ? (std::min)(w, sp + 1 / 60.0 / kSpoolUp) : (std::max)(w, sp - 1.25 / 60 / kSpoolDown);
        const double l = clampd(0.5 * a - kVzAssist * vz, 0, a * 1.15); vz += (l - G) / 60; }
      printf("helicopter engine off, half collective: %.1f m/s down, rotor at %.0f%%\n", -vz / 100, sp * 100); if (vz > -500 || vz < -2000) return 25; }
#ifdef HELI_SELFTEST
    if (int r = slingTest(csvPath)) return r;
    if (int r = waterTest()) return r;
    if (int r = partTest()) { printf("parts in the water: step %d\n", r); return 98; }
    if (int r = flightTest(csvPath, {cessnaDefaults(), airlinerDefaults()})) return r;
    if (int r = flight::selfTest(dataDir)) return 80 + r;
    if (int r = snd::selfTest(wavDir)) return 50 + r;
#endif
    return 0;
}

// One flight engine per game: two of them would both patch the pedals and both push the same aircraft.
static bool onlyEngine() {
    static HANDLE m = CreateMutexW(nullptr, FALSE, (L"Local\\MT_FlightEngine_" + std::to_wstring(GetCurrentProcessId())).c_str());
    if (!m || GetLastError() == ERROR_ALREADY_EXISTS) { MT_LOG("OFF: another flight engine is already running in this game"); return false; }
#ifdef FLIGHT_FRAMEWORK
    for (const wchar_t* o : {L"mt_plugin_AircraftLab.dll", L"mt_plugin_Volo.dll"})
        if (GetFileAttributesW((gameDir() + L"plugins\\" + o).c_str()) != INVALID_FILE_ATTRIBUTES) { MT_LOG("OFF: %ls is installed too, it flies the same way: remove it from the plugins folder to use this one", o); return false; }
#endif
    return true;
}
inline int HeliInit(const MtApi* a) {
    if (!attach(a)) return 1;
    if (iniDisabled(INI)) return 0;
    if (!onlyEngine()) return 0;
    CreateThread(nullptr, 0, run, nullptr, 0, nullptr);
    return 0;
}
}  // namespace heli
