// heli_cargo.hpp -- doors and freight (27 Dec 2026, air13; the user: "on the big plane, how would I put cargo in?"); included by heli.hpp, namespace heli.
// Everything is a key of the aircraft's own aircraft.ini section, nothing here names a class or a place:
//   MainDoor=<door component>      the pilot's door key (General DoorKey, \) works it
//   LoaderDoor=<name prefix>       the ramp's sections: they move once the main door is up, and fold before it shuts
//   LoaderFoot=x,y,z  LoaderRange= the ramp's foot (vehicle frame, cm): what lies round it is what gets loaded
//   LoaderSwitch=<door component>  the lever that loads / unloads. Doors, ramps and levers are all the game's own doors, pressed with its own interact key and
//                                  its own prompt. air17: the prompt says what the press will do now (leverWord), and every piece slides up or down the ramp in sight
//   Aisle=x0,x1,y,z                 the cabin's walkway: whoever leaves a seat stands there, on the floor (heli_cabin.hpp)
// A second and third hold: the same keys with a 2 / 3 behind them. A hold whose main door the aircraft does not have is skipped, so one section serves every
// version of a type. The cargo space nearest to the foot is the hold's own.
// Loading and unloading: one piece after the other, by the host's machine, whoever presses (it moves the pieces, the others see them slide).
// The game's own calls do the work: ServerToggleDoor, ServerLoadCargo (its own fit test and packing), ServerStrapCargo; out of the hold as its own pick-up does it (takeOut).
struct Hold { std::wstring main, loader, sw; V foot; bool hasFoot = false; double range = 600; };
using Holds = std::vector<Hold>;
static Holds readHold(const wchar_t* sec) {
    Holds r;
    for (const wchar_t* n : {L"", L"2", L"3"}) {
        auto k = [&](const wchar_t* key) { return std::wstring(key) + n; };
        Hold a; a.main = srcGet(sec, k(L"MainDoor").c_str()); a.loader = srcGet(sec, k(L"LoaderDoor").c_str()); a.sw = srcGet(sec, k(L"LoaderSwitch").c_str()); a.range = srcNum(sec, L"LoaderRange", 600);
        a.hasFoot = swscanf(srcGet(sec, k(L"LoaderFoot").c_str()).c_str(), L"%lf,%lf,%lf", &a.foot.x, &a.foot.y, &a.foot.z) == 3;
        if (!a.main.empty()) r.push_back(a);
    }
    return r;
}
static Holds heliHold; static std::unordered_map<std::string, Holds> planeHold;
static const Holds& holdsOf(const Craft& h) { static const Holds none; if (h.kind == HELI && !h.hp->data) return heliHold; const Profile* p = h.pf ? h.pf : h.hp; auto i = planeHold.find(p->sec); return i == planeHold.end() ? none : i->second; }

static std::string tipText; static double tipUntil = -1; static bool tipWarn = false;   // one short line over the instruments / the walking player
static void tip(const char* t, double secs = 2.5, bool warn = false) { tipText = t; tipUntil = now_s + secs; tipWarn = warn; }

// air29 (29 Dec, a1cf: the bought helicopter, loaded from the save, cost 0.8 to 9 s a frame in the physics beside it; its pad off and on again: 75 fps): a pad made solid before the game had put the saved aircraft in
// its place and let its body go stayed wrong inside that body. So a pad is solid only on a body that simulates and has not been set down somewhere else, and is made solid afresh each time that begins.
struct PadWake { bool sim = false; double since = -1; V at;
    bool ready(bool simNow, const V& p, double speed, double t, bool* drop) {   // drop: what is solid now has to go first
        const V d = p - at; const bool jumped = since < 0 || sqrt(d.x * d.x + d.y * d.y + d.z * d.z) > 500 + 2 * speed; at = p;      // 2 s of its own speed: no frame is longer
        *drop = !simNow || jumped || !sim; if (*drop) since = t;
        sim = simNow; return simNow && t - since >= 0.1; } };
struct Doors { std::vector<std::pair<Ref, std::wstring>> all; std::vector<Ref> spaces; double next = 0; int wasMain[3] = {0}, wasLoader[3] = {0}, wasSw[3] = {-1, -1, -1}, idx = -1; const wchar_t* word[3] = {}; double look = 0; Ref pad[3]; PadWake wake; int pose[3] = {-1, -1, -1} /* what the pad is: 1 the open ramp, 0 the folded one, -1 off */; bool lain[3] = {0}; double padNext[3] = {0}; std::map<std::wstring, double> end; /* by main door: how far out the drawn ramp reaches (LoaderFoot is where the cargo stands, up to 1.1 m further) */ };
static std::unordered_map<uintptr_t, Doors> doorsBy;
static int oDoorState = -1;
static int doorState(const Ref& r) { return alive(r) && oDoorState >= 0 ? get<uint8_t>(r.o + oDoorState) : 0; }   // 0 closed, 1 opening, 2 open, 3 closing, 4 stopped
static std::vector<uintptr_t> compsOf(uintptr_t actor, uintptr_t cls) {
    static uintptr_t f = api->find_object("Function", "K2_GetComponentsByClass", "Actor"); static const int pC = f ? off(f, "ComponentClass") : -1, pR = f ? off(f, "ReturnValue") : -1;
    std::vector<uintptr_t> r; if (!cls || pC < 0 || pR < 0) return r;
    alignas(16) unsigned char q[0x40] = {0}; memcpy(q + pC, &cls, 8); api->process_event(actor, f, q);
    uintptr_t d = 0; int n = 0; memcpy(&d, q + pR, 8); memcpy(&n, q + pR + 8, 4);
    for (int i = 0; d && i < n && i < 64; i++) r.push_back(get<uintptr_t>(d + 8ull * i));
    return r;
}
static Doors& doorsOf(const Craft& h) {
    static uintptr_t cD = api->find_object("Class", "MTVehicleDoorComponent", "/Script/MotorTown"), cS = api->find_object("Class", "MTVehicleCargoSpaceComponent", "/Script/MotorTown");
    if (oDoorState < 0 && cD) oDoorState = off(cD, "Net_DoorState");
    Doors& d = doorsBy[h.v.o];
    if (d.idx != h.v.idx) { d = Doors{}; d.idx = h.v.idx; }
    if (now_s < d.next) return d;
    d.next = now_s + 5; d.all.clear();
    for (uintptr_t c : compsOf(h.v.o, cD)) { const std::string n = objName(c); d.all.push_back({refOf(c), std::wstring(n.begin(), n.end())}); }
    d.spaces.clear(); for (uintptr_t c : compsOf(h.v.o, cS)) d.spaces.push_back(refOf(c));
    return d;
}
static bool isLoader(const Hold& a, const std::wstring& n) { return !a.loader.empty() && n.rfind(a.loader, 0) == 0; }
static uintptr_t mainDoor(const Doors& d, const Hold& a) { for (auto& e : d.all) if (!a.main.empty() && e.second == a.main && alive(e.first)) return e.first.o; return 0; }
static uintptr_t loader(const Doors& d, const Hold& a) { for (auto& e : d.all) if (isLoader(a, e.second) && alive(e.first)) return e.first.o; return 0; }
static bool anyMain(const Craft& h, const Doors& d) { for (auto& a : holdsOf(h)) if (mainDoor(d, a)) return true; return false; }
static V footOf(uintptr_t v, const Hold& a) { return vec(v, fLoc) + vec(v, fFwd) * a.foot.x + vec(v, fRight) * a.foot.y + vec(v, fUp) * a.foot.z; }
static Ref spaceOf(const Doors& d, V foot) {
    static uintptr_t f = api->find_object("Function", "K2_GetComponentLocation", "SceneComponent"); Ref r; double best = 1e18;
    for (auto& s : d.spaces) if (f && alive(s)) { const double q = len(vec(s.o, f) - foot); if (q < best) { best = q; r = s; } }
    return r;
}
static bool anyOpen(const Doors& d, const Holds& hs) {   // a lever that is down is no open door
    for (auto& e : d.all) if (doorState(e.first) && std::none_of(hs.begin(), hs.end(), [&](const Hold& a) { return a.sw == e.second; })) return true;
    return false;
}

// the order of the main door and the ramp behind it, decided by their states alone, so any press (the game's own, ours, another player's) ends well.
// returns what to command: {main, loader}, +1 open, -1 close, 0 leave
static std::pair<int, int> doorOrder(int wasMain, int main, int wasLoader, int ld) {
    if (main == 3 && ld != 0) return {1, ld == 3 ? 0 : -1};      // shutting on the ramp: open again, fold the ramp first
    if (main != 2 && (ld == 1 || ld == 2)) return {main == 1 ? 0 : 1, -1};   // the folded ramp was pressed from inside the hold: the door first
    if (main == 2 && wasMain != 2 && ld == 0) return {0, 1};     // up: the ramp folds out
    if (main == 2 && ld == 0 && wasLoader == 3) return {-1, 0};  // the ramp is in: shut
    return {0, 0};
}
// air26: a piece of cargo lies on the ramp (padTick): it stays out, and comes back if it had begun to fold
static int keepOut(int ld, int cmd, bool lain) { return !lain ? cmd : ld == 3 ? 1 : (std::max)(cmd, 0); }
static void sequence(Craft& h) {   // the authority works the ramp
    const Holds& hs = holdsOf(h); if (hs.empty()) return;
    if (fHasAuth) { bool auth = false; api->process_event(h.v.o, fHasAuth, &auth); if (!auth) return; }
    static void (*ctl)(uintptr_t, float) = [] { auto f = find_sig("40 53 48 83 EC 30 48 8B D9 0F 29 74 24 20 48 8B 89 E0 00 00 00 0F 28 F1 E8 ?? ?? ?? ?? 84 C0 0F 84 ?? ?? ?? ?? 80 BB ?? ?? 00 00 00 0F 85");
        MT_LOG("aircraft doors: the game's door control %s", f.size() == 1 ? "found" : "NOT found -- the loading ramp stays folded"); return (void (*)(uintptr_t, float))(f.size() == 1 ? f[0] : 0); }();
    Doors& d = doorsOf(h); if (!ctl) return;
    for (size_t i = 0; i < hs.size(); i++) {
        const Hold& a = hs[i]; const uintptr_t m = mainDoor(d, a), l = loader(d, a);
        if (m && !l && d.lain[i] && doorState(refOf(m)) == 3) for (auto& e : d.all) if (doorState(e.first) == 3) ctl(e.first.o, 1);   // a ramp that is the door itself, and the doors that move with it
        if (!m || !l) continue;
        const int ms = get<uint8_t>(m + oDoorState); int ls = get<uint8_t>(l + oDoorState);
        for (auto& e : d.all) if (isLoader(a, e.second) && alive(e.first)) { const int q = doorState(e.first); if (ls == 2 && q == 3) ls = 3; if (ls == 0 && q) ls = q; }   // the whole ramp counts as what any section of it does
        auto c = doorOrder(d.wasMain[i], ms, d.wasLoader[i], ls); c.second = keepOut(ls, c.second, d.lain[i]);
        d.wasMain[i] = ms; d.wasLoader[i] = ls;
        if (c.first) ctl(m, (float)c.first);
        if (c.second) for (auto& e : d.all) if (isLoader(a, e.second) && alive(e.first)) ctl(e.first.o, (float)c.second);
    }
}
static uintptr_t pcFn(const char* n) { return api->find_object("Function", n, "MotorTownPlayerController"); }
static void toggleDoor(uintptr_t door) {
    static uintptr_t f = pcFn("ServerToggleDoor"); static const int p = f ? off(f, "Door") : -1; const uintptr_t pc = playerPC();
    if (!pc || p < 0) return;
    unsigned char q[0x20] = {0}; memcpy(q + p, &door, 8); api->process_event(pc, f, q);
    MT_LOG("aircraft: door %s, was in state %d", objName(door).c_str(), get<uint8_t>(door + oDoorState));
}

// ---- loading ----
static int oCar = -1, oDrop = -1, oStrap = -1;
static std::vector<uintptr_t> actorsOf(uintptr_t cls, uintptr_t ctx) {
    static uintptr_t f = api->find_object("Function", "GetAllActorsOfClass", "GameplayStatics");
    static const int pW = f ? off(f, "WorldContextObject") : -1, pC = f ? off(f, "ActorClass") : -1, pO = f ? off(f, "OutActors") : -1;
    std::vector<uintptr_t> r; if (!cls || pW < 0 || pC < 0 || pO < 0) return r;
    static struct { uintptr_t d; int n, m; } list{0, 0, 0};       // the engine's own array: handed back every time, so it is reused, never freed by us
    alignas(16) unsigned char q[0x40] = {0}; memcpy(q + pW, &ctx, 8); memcpy(q + pC, &cls, 8); memcpy(q + pO, &list, 16);
    api->process_event(gsCDO, f, q); memcpy(&list, q + pO, 16);
    for (int i = 0; list.d && i < list.n; i++) { const uintptr_t c = get<uintptr_t>(list.d + 8ull * i); if (aliveObj(c)) r.push_back(c); }
    return r;
}
static std::vector<uintptr_t> looseAt(V foot, double range, uintptr_t me) {   // cargo lying round the foot (or in this player's hands), not in or on anything
    static uintptr_t cC = api->find_object("Class", "MTCargo", "/Script/MotorTown");
    std::vector<std::pair<double, uintptr_t>> r;
    if (cC && oCar < 0) { oCar = off(cC, "Net_CarrierComponent"); oDrop = off(cC, "Net_DroppedCargoSpace"); oStrap = off(cC, "Net_Strap"); }
#ifdef NO_CARGO_LOADING      // a build whose levers only open and close: build_air19n.bat
    return {};
#endif
    if (oCar < 0 || oDrop < 0 || oStrap < 0) return {};
    for (uintptr_t c : actorsOf(cC, me)) {
        const uintptr_t car = get<uintptr_t>(c + oCar); if (get<uintptr_t>(c + oDrop) || get<uintptr_t>(c + oStrap) || (car && outerOf(car) != me)) continue;
        const V p = vec(c, fLoc) - foot; const double dist = hypot(p.x, p.y); if (dist < range && fabs(p.z) < 450) r.push_back({dist, c});
    }
    std::sort(r.begin(), r.end()); std::vector<uintptr_t> o; for (auto& e : r) o.push_back(e.second); return o;
}
// air17 (the user: "I don't get what load/unload does"): a piece is seen going up the ramp, not swapped from the ground into the hold
// air20 (the user: cargo "looks awful going through" the ramp): it used to stay level on a straight line from the foot to the hold's floor, 34 cm under the airliner's
// ramp head. Now it lies on the ramp's surface: tilted as the ramp is, lifted over its head, round the ramp instead of through its side.
// The path is worked out in the ramp's own frame: s = out from the hull, l = beside the ramp's middle, z = over the ground.
struct Ramp { double foot, hinge, head, floor, in; };   // s of the foot and the hinge, z of the ramp's top there and of the hold's floor, s of the hold's middle
static const double RAMP_TOP = 7, RAMP_HALF = 115, OVER = 3;   // the sections' top over their underside (5.2 cm + slope), half the widest ramp, how far a piece rides over it
struct Step { V c; double tilt = 0; };                  // a piece's middle; tilt = the slope it lies on, radians, rising outwards
static std::array<V, 5> rampLine(const Ramp& r) { const double d = (std::max)(r.head - r.floor, 0.5); return {V{r.hinge - 1.1 * d, 0, r.floor}, V{r.hinge - 0.45 * d, 0, r.head}, V{r.hinge, 0, r.head}, V{r.foot, 0, RAMP_TOP}, V{r.foot + 12, 0, 0}}; }
static double rampZ(const Ramp& r, double s) {
    const auto p = rampLine(r); if (s <= p[0].x) return p[0].z;
    for (int i = 1; i < 5; i++) if (s <= p[i].x) return p[i - 1].z + (p[i].z - p[i - 1].z) * (s - p[i - 1].x) / (std::max)(p[i].x - p[i - 1].x, 1e-6);
    return 0;
}
static Step lieOn(const Ramp& r, double s, double a, double b, bool level = false) {   // a box, half length a and half height b, with the middle of its underside over s
    double t = 0; if (!level) for (int i = 0; i < 4; i++) { const double p = (std::max)(a, 45.0) * cos(t); t = atan2(rampZ(r, s + p) - rampZ(r, s - p), 2 * p); }
    const double p = a * cos(t), k = tan(t); double z = (std::max)(rampZ(r, s - p) + p * k, rampZ(r, s + p) - p * k);
    for (auto& q : rampLine(r)) if (fabs(q.x - s) < p) z = (std::max)(z, q.z - (q.x - s) * k);
    return {{s - sin(t) * b, 0, z + OVER + cos(t) * b}, t};
}
static double innerEnd(const Ramp& r, double a) { return (std::min)(r.in, rampLine(r)[0].x - a - 5); }
static std::vector<Step> wayUp(const Ramp& r, V from, double a, double w, double b) {   // w = half its width across the ramp
    std::vector<Step> o{{from, 0}}; const double out = r.foot + a + 15, g = OVER + b, side = (from.y < 0 ? -1 : 1) * (RAMP_HALF + 15 + w); double s = out, l = 0;
    if (from.x < r.foot && fabs(from.y) < RAMP_HALF && from.z - b > 0.5 * rampZ(r, from.x)) s = from.x, l = from.y;   // it lies on the ramp already
    else {
        o.push_back({{from.x, from.y, g}});
        if (from.x < out) { const double y = fabs(from.y) < fabs(side) ? side : from.y; o.push_back({{from.x, y, g}}); o.push_back({{out, y, g}}); }
        o.push_back({{out, 0, g}});
    }
    const double e = innerEnd(r, a), n = (std::max)(1.0, ceil((s - e) / 8));
    for (int i = 0; i <= n; i++) { Step q = lieOn(r, s + (e - s) * i / n, a, b); q.c.y = l * (1 - i / n); o.push_back(q); }
    o.push_back(lieOn(r, e, a, b, true)); return o;
}
static std::vector<Step> wayDown(const Ramp& r, V from, V to, double a, double b) {
    std::vector<Step> o{{from, 0}}; const double e = innerEnd(r, a), s = clampd(from.x, e, rampLine(r)[0].x - a - 5), out = r.foot + a + 15, n = ceil((out - s) / 8);
    { Step q = lieOn(r, from.x, a, b, true); q.c.y = from.y; q.c.z = (std::max)(q.c.z, from.z); o.push_back(q); }   // off the floor first
    o.push_back(lieOn(r, s, a, b, true)); for (int i = 0; i <= n; i++) o.push_back(lieOn(r, s + (out - s) * i / n, a, b));
    o.push_back({to, 0}); return o;
}
struct Slide { std::vector<Step> p; double t0 = 0, secs = 0; V o, ax, side, up, d, X, Z; };   // the ramp's frame in the world; the piece's origin from its middle and its axes when it lies level
static Step slideAt(const Slide& s, double t) {   // along the points at an even pace, soft at both ends
    double total = 0; for (size_t i = 1; i < s.p.size(); i++) total += len(s.p[i].c - s.p[i - 1].c);
    double d = smooth01((t - s.t0) / s.secs) * total;
    for (size_t i = 1; i < s.p.size(); i++) { const V e = s.p[i].c - s.p[i - 1].c; const double l = len(e); if (d <= l && l > 0) return {s.p[i - 1].c + e * (d / l), s.p[i - 1].tilt + (s.p[i].tilt - s.p[i - 1].tilt) * (d / l)}; d -= l; }
    return s.p.back();
}
static void slideStart(Slide& s, std::vector<Step> pts) { s.p = std::move(pts); double total = 0; for (size_t i = 1; i < s.p.size(); i++) total += len(s.p[i].c - s.p[i - 1].c); s.t0 = now_s; s.secs = clampd(total / 450, 0.8, 3.5); }
static V tilted(const Slide& s, V w, double t) { const double a = dot(w, s.ax), g = dot(w, s.up); return s.ax * (a * cos(t) - g * sin(t)) + s.side * dot(w, s.side) + s.up * (a * sin(t) + g * cos(t)); }
static V rotOf(V X, V Z) {   // the engine's pitch, yaw, roll of these forward and up axes
    const double yaw = atan2(X.y, X.x), pitch = atan2(X.z, hypot(X.x, X.y)); const V S{-sin(yaw), cos(yaw), 0}; return {pitch / D2R, yaw / D2R, atan2(dot(Z, S), dot(cross(Z, X), S)) / D2R};
}
static V toRamp(const Slide& s, V w) { const V d = w - s.o; return {dot(d, s.ax), dot(d, s.side), dot(d, s.up)}; }
static bool authority(uintptr_t v) { bool a = false; if (fHasAuth) api->process_event(v, fHasAuth, &a); return a; }
// The game's own three steps of picking a piece up out of a hold (ServerPickupCargo's body, read from 0.7.21, 28 Dec): off both of the space's lists with its carrier cleared, strap
// gone, and "physics / collision" set for every machine. ServerRemoveDroppedCargo, used until air20, only edits the list of pieces that FELL out: the hold kept them all.
static void* native(const char* sig, const char* what, int into = 0) { auto f = find_sig(sig); MT_LOG("aircraft cargo: the game's %s %s", what, f.size() == 1 ? "found" : "NOT found"); return f.size() == 1 ? (void*)(f[0] - into) : nullptr; }   // into: how far inside the function the pattern starts
static bool takeOut(uintptr_t space, uintptr_t cargo) {
    static auto off_ = (void (*)(uintptr_t, uintptr_t, bool))native("48 81 EC 20 01 00 00 4C 8B F1 41 0F B6 D8 48 8B 89 E0 00 00 00 48 8B F2 E8 ?? ?? ?? ?? 84 C0", "take-out", 14);   // the loader has its own 14-byte jump on the first bytes
    static auto loose = (void (*)(uintptr_t))native("40 57 48 83 EC 20 48 8B F9 48 8B 89 28 06 00 00 48 85 C9 0F 84 ?? ?? ?? ?? 48 8B 01 33 D2 48 89 5C 24 30 FF 90 70 04 00 00 48 8B 57 28", "unstrapping");
    if (!off_ || !loose) return false;
    off_(space, cargo, true); if (oStrap >= 0 && get<uintptr_t>(cargo + oStrap)) loose(cargo);
    return true;
}
// a piece on the ramp touches nothing: dragged through the hull it shoved a parked freighter 7 m sideways each time, into the sea after sixteen (28 Dec, in game)
// air21: and it does not fall either: with physics left on it kept gathering speed all the way down (3 s = 29 m/s) and jumped 2 m off the ground when its collision came back
static void solid(uintptr_t c, bool on) {
    static auto set = (void (*)(uintptr_t, bool, int))native("40 55 53 56 57 41 56 48 8D AC 24 10 FF FF FF 48 81 EC F0 01 00 00 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 85 E8 00 00 00 45 8B F0 88 91 D4 04 00 00", "physics switch");
    if (set) { set(c, on, on ? 3 : 0); if (on) stopBody(c); return; }
    static uintptr_t f = api->find_object("Function", "SetActorEnableCollision", "Actor"); static const int p = f ? off(f, "bNewActorEnableCollision") : -1; if (p < 0) return;
    unsigned char q[0x10] = {0}; q[p] = on; if (on) stopBody(c); api->process_event(c, f, q);
}
static void putCargo(uintptr_t c, const Slide& s, const Step& q) {
    static const int pL = fSetLocRot ? off(fSetLocRot, "NewLocation") : -1, pR = fSetLocRot ? off(fSetLocRot, "NewRotation") : -1, pT = fSetLocRot ? off(fSetLocRot, "bTeleport") : -1; if (pL < 0 || pR < 0 || pT < 0) return;
    const V at = s.o + s.ax * q.c.x + s.side * q.c.y + s.up * q.c.z + tilted(s, s.d, q.tilt), r = rotOf(tilted(s, s.X, q.tilt), tilted(s, s.Z, q.tilt));
    alignas(16) unsigned char k[0x200] = {0}; memcpy(k + pL, &at, 24); memcpy(k + pR, &r, 24); k[pT] = 1; api->process_event(c, fSetLocRot, k);
}
static void cargoSound(uintptr_t v, const wchar_t* path, V at) {   // the game's own metal sounds, on the machine that moves the piece
    static uintptr_t f = api->find_object("Function", "PlaySoundAtLocation", "GameplayStatics"); static const std::wstring att = L"/Game/Sounds/DefaultAttenuation.DefaultAttenuation";
    if (!f || !softload::ready(v, {path, att})) return;
    const uintptr_t snd = softload::resident(path), a = softload::resident(att); if (!snd) return;
    alignas(16) unsigned char q[0x100] = {0}; const float one = 1;
    memcpy(q + off(f, "WorldContextObject"), &v, 8); memcpy(q + off(f, "Sound"), &snd, 8); memcpy(q + off(f, "Location"), &at, 24); memcpy(q + off(f, "VolumeMultiplier"), &one, 4); memcpy(q + off(f, "PitchMultiplier"), &one, 4); memcpy(q + off(f, "AttenuationSettings"), &a, 8);
    api->process_event(gsCDO, f, q);
}
static const wchar_t *kLift = L"/Game/Sounds/Effect/MetalSqueak/MetalPickup.MetalPickup", *kSetDown = L"/Game/Sounds/Effect/MetalSqueak/MetalPutdown.MetalPutdown", *kStrapSnd = L"/Game/Sounds/Strap/SC_Strap.SC_Strap";
static void boundsOf(uintptr_t c, V& mid, V& ext) {
    static uintptr_t fB = api->find_object("Function", "GetActorBounds", "Actor"); mid = vec(c, fLoc); ext = {50, 50, 50}; if (!fB) return;
    for (int only : {1, 0}) { alignas(16) unsigned char q[0x60] = {0}; q[off(fB, "bOnlyCollidingComponents")] = (unsigned char)only; api->process_event(c, fB, q); V e; memcpy(&e, q + off(fB, "BoxExtent"), 24); if (e.z > 1) { memcpy(&mid, q + off(fB, "Origin"), 24); ext = e; return; } }
}
static double hingeHeight(uintptr_t v, uintptr_t part) { return part ? dot(vec(part, fCompLoc) - vec(v, fLoc), vec(v, fUp)) : -1e9; }
struct Box { double a, w, b; V mid; };                 // half length up the ramp, half width across it, half height, middle (ramp frame)
static Ramp rampOf(Slide& s, Box& x, uintptr_t v, uintptr_t space, const Hold& h, uintptr_t cargo) {   // the frame, the ramp and the piece as they stand now
    static uintptr_t fSc = api->find_object("Function", "K2_GetComponentScale", "SceneComponent"); const V sc = fSc ? vec(space, fSc) : V{1, 1, 1}, f = h.foot;
    const bool tail = fabs(f.x) > fabs(f.y) && fabs(f.y) < 1; const V fw = vec(v, fFwd), rt = vec(v, fRight);   // a tail ramp's foot is behind, a side ramp's beside
    s = Slide{}; s.up = vec(v, fUp); s.ax = tail ? fw * (f.x < 0 ? -1 : 1) : rt * (f.y < 0 ? -1 : 1); s.side = tail ? rt : fw; s.o = vec(v, fLoc) + s.side * (tail ? f.y : f.x) + s.up * f.z;
    const V in = toRamp(s, vec(space, fCompLoc)); Ramp r{tail ? fabs(f.x) : fabs(f.y), 0, 0, in.z - 50 * sc.z, in.x};
    const Doors& d = doorsBy[v]; { auto e = d.end.find(h.main); if (e != d.end.end()) r.foot = e->second; } uintptr_t top = 0;     // the section hinged on the hull is the highest one while the ramp is out; a ramp that is the door itself has only that
    for (auto& e : d.all) if (isLoader(h, e.second) && alive(e.first) && (!top || hingeHeight(v, e.first.o) > hingeHeight(v, top))) top = e.first.o;
    if (!top) top = mainDoor(d, h);
    const V hg = top ? toRamp(s, vec(top, fCompLoc)) : V{in.x + 50 * (tail ? sc.x : sc.y), 0, r.floor}; r.hinge = clampd(hg.x, r.in, r.foot - 50);
    r.head = (std::max)(hg.z + RAMP_TOP * hypot(hg.z, r.foot - r.hinge) / (r.foot - r.hinge), r.floor + 0.5);
    if (!cargo) return r;
    V mid, ext; boundsOf(cargo, mid, ext); s.d = vec(cargo, fLoc) - mid; s.X = vec(cargo, fFwd); s.Z = vec(cargo, fUp);
    x = {fabs(s.ax.x) * ext.x + fabs(s.ax.y) * ext.y, fabs(s.side.x) * ext.x + fabs(s.side.y) * ext.y, ext.z, toRamp(s, mid)}; return r;
}
// ---- air26 (the user: "plane ramp no collision with cargo"): the ramp's sections only answer questions (QueryOnly: feet, wheels, the game's prompts), and cargo is moved by the physics,
// which never asks: every piece, the game's own as well as ours, fell through. So each ramp has a pad: one hidden box under its drawn top, or in the doorway while it is folded, that only
// cargo and loose bodies touch. Feet, wheels, the ground and the hull pass it as before. It never moves while it is solid: nothing on it is thrown.
static const double PAD = 10;                          // half its thickness: thick, so nothing falls through it in one frame
struct PadAt { double x, z, pitch, half; };            // middle (out from the hull, over the ground), slope in degrees, half its length
static PadAt padOpen(const Ramp& r) { const double dx = r.foot - r.hinge, dz = RAMP_TOP - r.head, l = hypot(dx, dz); return {(r.hinge + r.foot) / 2 + dz / l * PAD, (r.head + RAMP_TOP) / 2 - dx / l * PAD, atan2(dz, dx) / D2R, l / 2}; }
static PadAt padAlong(const std::vector<std::pair<double, double>>& t) {   // the straight line through the drawn top's points (out, height), first to last
    double n = (double)t.size(), sx = 0, sz = 0, xx = 0, xz = 0; for (auto& e : t) sx += e.first, sz += e.second, xx += e.first * e.first, xz += e.first * e.second;
    const double k = (n * xz - sx * sz) / (n * xx - sx * sx), c = (sz - k * sx) / n, a = t.front().first, b = t.back().first, l = hypot(b - a, k * (b - a));
    return {(a + b) / 2 + k * (b - a) / l * PAD, k * (a + b) / 2 + c - (b - a) / l * PAD, atan(k) / D2R, l / 2};
}
static std::vector<std::pair<double, double>> rampTop(const Doors& d, const Hold& a, uintptr_t m, const Slide& s, const Ramp& r) {   // the drawn ramp's middle line, looked at from above on its own sections
    static uintptr_t f = api->find_object("Function", "K2_LineTraceComponent", "PrimitiveComponent"); static const int pA = f ? off(f, "TraceStart") : -1, pB = f ? off(f, "TraceEnd") : -1, pC = f ? off(f, "bTraceComplex") : -1, pH = f ? off(f, "HitLocation") : -1, pR = f ? off(f, "ReturnValue") : -1;
    std::vector<std::pair<double, double>> o; if (pA < 0 || pB < 0 || pC < 0 || pH < 0 || pR < 0 || pR > 0x3f0) return o;
    for (double x = r.hinge + 4; x < r.foot + 20; x += 8) {
        double z = -1e9; const V A = s.o + s.ax * x + s.up * (r.head + 60), B = s.o + s.ax * x - s.up * 40;
        for (auto& e : d.all) if (alive(e.first) && (a.loader.empty() ? e.first.o == m : isLoader(a, e.second))) {
            alignas(16) unsigned char q[0x400] = {0}; memcpy(q + pA, &A, 24); memcpy(q + pB, &B, 24); q[pC] = 1; api->process_event(e.first.o, f, q); if (!q[pR]) continue;
            V h; memcpy(&h, q + pH, 24); z = (std::max)(z, toRamp(s, h).z);
        }
        if (z > -1e8) o.push_back({x, z});
    }
    return o;
}
static PadAt padShut(double hinge, double z, double height) { return {hinge + PAD, z + height / 2, 90, height / 2}; }
// the pose comes from where the ramp's parts stand in the world: after a load far from the player they were still 11 km off, and a box that far out made the aircraft's body so big that every ground triangle was looked at (0.1 fps)
static bool padSane(const PadAt& p, const Ramp& r) { return p.x > -300 && p.x < r.foot + 300 && p.z > -300 && p.z < 1200 && p.half < 1200; }
// air30: and where the box really stands is read back before it turns solid: want = its place on the aircraft, got = its distance in the world, both from the aircraft's own middle
static bool padThere(double want, double got) { return got < 3000 && fabs(got - want) < 100; }
enum { PAD_CLEAR, PAD_IN, PAD_ON };                                // a piece of cargo and the open ramp's surface
static int lies(const Ramp& r, const Box& x, double half) {
    if (x.mid.x < r.hinge - x.a || x.mid.x > r.foot + x.a || fabs(x.mid.y) > half + x.w) return PAD_CLEAR;
    const double d = x.mid.z - rampZ(r, clampd(x.mid.x, r.hinge, r.foot)); if (d < -x.b - 2 * PAD || d > x.b + 30) return PAD_CLEAR;
    return d > 0 && x.mid.x > r.hinge && x.mid.x < r.foot && fabs(x.mid.y) < half ? PAD_ON : PAD_IN;
}
static bool onRamp(uintptr_t v, uintptr_t space, const Hold& a, uintptr_t cargo) { Slide s; Box x; const Ramp r = rampOf(s, x, v, space, a, cargo); return lies(r, x, RAMP_HALF) == PAD_ON; }
static uintptr_t fAddComp, fFinishComp;
static uintptr_t makePad(uintptr_t v) {
    static uintptr_t cB = api->find_object("Class", "BoxComponent", "/Script/Engine"), fAll = api->find_object("Function", "SetCollisionResponseToAllChannels", "PrimitiveComponent"), fCh = api->find_object("Function", "SetCollisionResponseToChannel", "PrimitiveComponent"),
                     fTy = api->find_object("Function", "SetCollisionObjectType", "PrimitiveComponent"), fEn = api->find_object("Function", "SetCollisionEnabled", "PrimitiveComponent"), fM = api->find_object("Function", "SetMassOverrideInKg", "PrimitiveComponent");
    if (!cB || !fAll || !fCh || !fTy || !fEn || !fM || !fAddComp || !fFinishComp) return 0;
    const double xf[12] = {0, 0, 0, 1, 0, 0, 0, 0, 1, 1, 1, 0}; alignas(16) unsigned char p[0x100] = {0}, f[0x100] = {0};
    memcpy(p + off(fAddComp, "Class"), &cB, 8); memcpy(p + off(fAddComp, "RelativeTransform"), xf, 96); p[off(fAddComp, "bDeferredFinish")] = 1; api->process_event(v, fAddComp, p);
    const uintptr_t c = get<uintptr_t>((uintptr_t)p + off(fAddComp, "ReturnValue")); if (!c) return 0;
    unsigned char q[0x20] = {0}; api->process_event(c, fEn, q); api->process_event(c, fAll, q);                            // no collision, every channel ignored
    q[off(fTy, "Channel")] = 6; api->process_event(c, fTy, q);                                                              // a vehicle's own part, as a truck's bed
    for (int ch : {5, 7, 16}) { memset(q, 0, sizeof q); q[off(fCh, "Channel")] = (unsigned char)ch; q[off(fCh, "NewResponse")] = 2; api->process_event(c, fCh, q); }   // PhysicsBody, Destructible, the game's Cargo
    memset(q, 0, sizeof q); const float kg = 1; memcpy(q + off(fM, "MassInKg"), &kg, 4); q[off(fM, "bOverrideMass")] = 1; api->process_event(c, fM, q);   // it becomes part of the aircraft's body and must not weigh on it
    memcpy(f + off(fFinishComp, "Component"), &c, 8); memcpy(f + off(fFinishComp, "RelativeTransform"), xf, 96); api->process_event(v, fFinishComp, f);
    return c;
}
static void padSolid(uintptr_t c, bool on) { static uintptr_t f = api->find_object("Function", "SetCollisionEnabled", "PrimitiveComponent"); if (!f) return; unsigned char q[0x10] = {0}; q[0] = on ? 2 : 0; api->process_event(c, f, q); }   // physics only: no trace, no prompt, no foot meets it
static void padTick(Craft& h) {   // on every machine: each one moves cargo of its own
    const Holds& hs = holdsOf(h); if (hs.empty()) return;
    static uintptr_t fB = api->find_object("Function", "GetLocalBounds", "StaticMeshComponent"), fE = api->find_object("Function", "SetBoxExtent", "BoxComponent");
    static const int pMin = fB ? off(fB, "Min") : -1, pMax = fB ? off(fB, "Max") : -1, pE = fE ? off(fE, "InBoxExtent") : -1; if (pMin < 0 || pMax < 0 || pE < 0) return;
    Doors& d = doorsOf(h); const uintptr_t v = h.v.o;
    uintptr_t root = 0; api->process_event(v, fRoot, &root); unsigned char sim[0x20] = {0}; if (aliveObj(root) && api->is_a(classOf(root), cPrim)) api->process_event(root, fIsSim, sim);
    bool drop = false; const bool ready = d.wake.ready(sim[oSimRet] != 0, vec(v, fLoc), len(vec(v, fVel)), now_s, &drop);
    if (drop) for (int i = 0; i < 3; i++) if (d.pose[i] >= 0) { if (alive(d.pad[i])) padSolid(d.pad[i].o, false); d.pose[i] = -1; d.padNext[i] = 0; }
    if (!ready) return;
    for (size_t i = 0; i < hs.size() && i < 3; i++) {
        const Hold& a = hs[i]; const uintptr_t m = mainDoor(d, a); if (!m || !a.hasFoot) continue;
        int n = 0, out = 0, in = 0; uintptr_t low = 0;
        for (auto& e : d.all) if (alive(e.first) && (a.loader.empty() ? e.first.o == m : isLoader(a, e.second))) { const int s = doorState(e.first); n++; out += s == 2; in += s == 0; if (!low || hingeHeight(v, e.first.o) < hingeHeight(v, low)) low = e.first.o; }
        if (!n) continue;
        const int want = out == n ? 1 : in == n ? 0 : -1; if (want == d.pose[i] && want >= 0) { d.lain[i] = false; continue; }
        if (now_s < d.padNext[i] && !(want < 0 && d.pose[i] == 1 && !d.lain[i])) continue;        // it begins to fold: looked at in the same frame
        d.padNext[i] = now_s + 0.25; const Ref sp = spaceOf(d, footOf(v, a)); if (!alive(sp)) continue;
        if (!alive(d.pad[i])) { if (want < 0) continue; const uintptr_t c = makePad(v); if (!c) { d.padNext[i] = now_s + 60; MT_LOG("aircraft: no pad for the ramp of %s", objName(classOf(v)).c_str()); continue; } d.pad[i] = refOf(c); }
        Slide s; Box x; Ramp r = rampOf(s, x, v, sp.o, a, 0); std::vector<std::pair<double, double>> line;
        if (want == 1) { line = rampTop(d, a, m, s, r); if (line.size() > 9 && line.back().first - line.front().first > 100) { d.end[a.main] = line.back().first + 4; r = rampOf(s, x, v, sp.o, a, 0); } else line.clear(); }
        unsigned char q[0x40] = {0}; api->process_event(low, fB, q); const bool tail = fabs(a.foot.x) > fabs(a.foot.y) && fabs(a.foot.y) < 1; double lo[3], hi[3]; memcpy(lo, q + pMin, 24); memcpy(hi, q + pMax, 24);
        const double half = clampd((tail ? hi[1] - lo[1] : hi[0] - lo[0]) / 2, 30, RAMP_HALF), hinge = toRamp(s, vec(low, fCompLoc)).x, hz = hingeHeight(v, low);
        const PadAt p = want == 1 ? line.empty() ? padOpen(r) : padAlong(line) : padShut(hinge, hz, (std::min)(180.0, 2 * padOpen(r).half / n));
        if (want >= 0 && !padSane(p, r)) {
            static double said = -100; if (now_s - said > 60) { said = now_s; MT_LOG("aircraft: the ramp of %s is not in its place yet (%.0f m out), no box for it", objName(classOf(v)).c_str(), p.x / 100); }
            if (d.pose[i] >= 0) { padSolid(d.pad[i].o, false); d.pose[i] = -1; }
            continue; }
        const auto loose = looseAt(footOf(v, a), 1200, v);
        if (want < 0) {   // on its way: what lies on it keeps it out (sequence), else it lets go
            d.lain[i] = false; if (d.pose[i] == 1) for (uintptr_t c : loose) if (onRamp(v, sp.o, a, c)) d.lain[i] = true;
            if (d.lain[i]) MT_LOG("aircraft: cargo lies on the ramp of %s, it stays out", objName(classOf(v)).c_str());
            else if (d.pose[i] >= 0) { padSolid(d.pad[i].o, false); d.pose[i] = -1; }
            continue;
        }
        bool wait = false;
        for (uintptr_t c : loose) {   // nothing may stand in the pad when it turns solid: the physics would throw it
            Slide cs; Box b; const Ramp cr = rampOf(cs, b, v, sp.o, a, c);
            if (want == 0) { wait |= fabs(b.mid.y) < half + b.w && fabs(b.mid.x - p.x) < PAD + b.a && fabs(b.mid.z - p.z) < p.half + b.b; continue; }
            if (lies(cr, b, half) == PAD_CLEAR || b.mid.z - rampZ(cr, clampd(b.mid.x, cr.hinge, cr.foot)) > b.b + OVER) continue;
            if (!authority(v)) { wait = true; continue; }
            Step q2 = lieOn(cr, b.mid.x, b.a, b.b); q2.c.y = b.mid.y; putCargo(c, cs, q2); stopBody(c); MT_LOG("aircraft: %s stood where the ramp came down, now on it", objName(classOf(c)).c_str());
        }
        if (wait) continue;
        const V ext{p.half, half, PAD}; memset(q, 0, sizeof q); memcpy(q + pE, &ext, 24); api->process_event(d.pad[i].o, fE, q);
        padSolid(d.pad[i].o, false); const double side = tail ? a.foot.y : a.foot.x, sign = (tail ? a.foot.x : a.foot.y) < 0 ? -1 : 1;
        relLoc(d.pad[i], tail ? sign * p.x : side, tail ? side : sign * p.x, a.foot.z + p.z); relRot(d.pad[i], p.pitch, tail ? (sign < 0 ? 180 : 0) : 90 * sign, 0);
        const double far_ = len(vec(d.pad[i].o, fCompLoc) - vec(v, fLoc)), due = len(V{p.x, side, a.foot.z + p.z});
        if (!padThere(due, far_)) {   // off, and set again in 0.25 s
            static double said = -100; if (now_s - said > 60) { said = now_s; MT_LOG("aircraft: the box of the ramp of %s stands %.1f m from its middle and not %.1f, it stays off", objName(classOf(v)).c_str(), far_ / 100, due / 100); }
            d.pose[i] = -1; continue; }
        padSolid(d.pad[i].o, true);
        d.pose[i] = want; d.lain[i] = false;
        MT_LOG("aircraft: the %s ramp of %s holds cargo: %.0f x %.0f cm, slope %.1f, %zu points of its top, box %.1f m from its middle", want ? "open" : "folded", objName(classOf(v)).c_str(), 2 * p.half, 2 * half, p.pitch, line.size(), far_ / 100);
    }
}
static std::vector<uintptr_t> inSpace(uintptr_t space) {   // last in, first out
    static uintptr_t cS = api->find_object("Class", "MTVehicleCargoSpaceComponent", "/Script/MotorTown"); static const int oC = cS ? off(cS, "Net_Cargos") : -1, oD = cS ? off(cS, "Net_DroppedCargos") : -1;
    std::vector<uintptr_t> r; if (oC < 0 || oD < 0) return r;
    for (int o : {oD, oC}) { const uintptr_t p = get<uintptr_t>(space + o); const int n = get<int>(space + o + 8); for (int i = 0; p && i < n && i < 512; i++) { const uintptr_t c = get<uintptr_t>(p + 8ull * i); if (aliveObj(c) && std::find(r.begin(), r.end(), c) == r.end()) r.push_back(c); } }
    std::reverse(r.begin(), r.end()); return r;
}
// (hold, kind of cargo) -> how many pieces were in the hold when the game refused it: not offered again until fewer are in there. 0 = an empty hold refused it, so never (trash bags).
// shortcut: known to the machine that loads; a guest's lever still counts such a piece as loadable
static std::map<std::pair<uintptr_t, uintptr_t>, size_t> refused;
static bool offered(const std::map<std::pair<uintptr_t, uintptr_t>, size_t>& no, uintptr_t space, uintptr_t kind, size_t inside) { auto i = no.find({space, kind}); return i == no.end() || inside < i->second; }
static std::vector<uintptr_t> packable(std::vector<uintptr_t> l, const Ref& space) { const size_t n = alive(space) ? inSpace(space.o).size() : 0; l.erase(std::remove_if(l.begin(), l.end(), [&](uintptr_t c) { return !offered(refused, space.o, classOf(c), n); }), l.end()); return l; }
static std::vector<uintptr_t> toLoad(uintptr_t v, const Ref& space, const Hold& a, V foot, uintptr_t me) {   // round the ramp's foot or anywhere on the ramp
    auto l = looseAt(foot, 1200, me); l.erase(std::remove_if(l.begin(), l.end(), [&](uintptr_t c) { const V p = vec(c, fLoc) - foot; return !(hypot(p.x, p.y) < a.range && fabs(p.z) < 300) && !(alive(space) && onRamp(v, space.o, a, c)); }), l.end()); return packable(l, space);
}
struct Loading { std::vector<Ref> todo; Ref cur, craft, space; double at = 0; int done = 0, total = 0; V foot, lay; Hold ramp; Slide sl; bool sliding = false, asked = false; Ref pc; } loading;   // asked: a guest's machine, the host is given time to do it
static void stopLoading() { if ((loading.sliding || loading.cur.o) && !loading.sl.p.empty() && alive(loading.cur)) { putCargo(loading.cur.o, loading.sl, loading.sl.p[0]); solid(loading.cur.o, true); } loading = Loading{}; }   // a piece on its way goes back to where it lay
static bool hostLoads = false;                          // seen once: the host does it, a guest's machine never again
static void loadTick() {   // one piece after the other: up the ramp, into the hold, looked at half a second later, strapped down
    if (!loading.cur.o && loading.todo.empty()) return;
    static uintptr_t fL = pcFn("ServerLoadCargo"), fS = pcFn("ServerStrapCargo"); const uintptr_t pc = alive(loading.pc) ? loading.pc.o : 0;
    if (!fL || !pc || !alive(loading.craft) || !alive(loading.space)) { stopLoading(); return; }
    if (loading.sliding) {
        if (!alive(loading.cur)) { loading.sliding = false; loading.cur = Ref{}; return; }
        putCargo(loading.cur.o, loading.sl, slideAt(loading.sl, now_s));
        if (now_s < loading.sl.t0 + loading.sl.secs) return;
        loading.sliding = false;
    } else {
        if (now_s < loading.at) return;
        if (loading.cur.o) {
            const bool in = alive(loading.cur) && (get<uintptr_t>(loading.cur.o + oCar) == loading.space.o || get<uintptr_t>(loading.cur.o + oDrop) == loading.space.o);
            MT_LOG("aircraft: cargo %s %s the hold", alive(loading.cur) ? objName(classOf(loading.cur.o)).c_str() : "(gone)", in ? "is in" : "did NOT go into");
            if (!in) {   // it stands where it lay again; the other kinds still get their turn (22:44, 28 Dec: one trash bag kept every box out)
                const uintptr_t kind = alive(loading.cur) ? classOf(loading.cur.o) : 0; const size_t n = inSpace(loading.space.o).size();
                if (kind) refused[{loading.space.o, kind}] = n;
                if (alive(loading.cur) && !loading.sl.p.empty()) { putCargo(loading.cur.o, loading.sl, loading.sl.p[0]); solid(loading.cur.o, true); }
                loading.todo.erase(std::remove_if(loading.todo.begin(), loading.todo.end(), [&](const Ref& c) { return !alive(c) || classOf(c.o) == kind; }), loading.todo.end());
                MT_LOG("aircraft: the game refused it with %zu piece(s) in the hold: %s", n, n ? "not offered again until fewer are in there" : "never offered again"); cargoSound(loading.craft.o, kSetDown, loading.foot);
                loading.cur = Ref{}; loading.sl = Slide{}; return;
            }
            loading.done++;
            if (fS) { unsigned char q[0x20] = {0}; memcpy(q + off(fS, "Cargo"), &loading.cur.o, 8); api->process_event(pc, fS, q); }
            cargoSound(loading.craft.o, kStrapSnd, vec(loading.cur.o, fLoc)); loading.cur = Ref{}; loading.sl = Slide{};
            if (loading.todo.empty()) return;
        }
        if (loading.asked) {   // still where it lay after 2.5 s: that host has no plugin (or an older one), the pieces go straight in by our own calls
            loading.asked = false; const Ref c = loading.todo.front();
            if (!alive(c) || get<uintptr_t>(c.o + oCar) || len(vec(c.o, fLoc) - loading.lay) > 30) { hostLoads = true; loading = Loading{}; return; }
        }
        loading.cur = loading.todo.front(); loading.todo.erase(loading.todo.begin()); loading.sl = Slide{};
        if (!alive(loading.cur)) { loading.cur = Ref{}; return; }
        if (authority(loading.craft.o) && !get<uintptr_t>(loading.cur.o + oCar)) {
            Box x; const Ramp r = rampOf(loading.sl, x, loading.craft.o, loading.space.o, loading.ramp, loading.cur.o);
            slideStart(loading.sl, wayUp(r, x.mid, x.a, x.w, x.b)); loading.sliding = true; solid(loading.cur.o, false); cargoSound(loading.craft.o, kLift, vec(loading.cur.o, fLoc));
            MT_LOG("aircraft: %s (%.0f x %.0f x %.0f cm) goes up: ramp foot %.0f out, head %.0f out %.0f high, floor %.0f", objName(classOf(loading.cur.o)).c_str(), 2 * x.a, 2 * x.w, 2 * x.b, r.foot, r.hinge, r.head, r.floor); return;
        }
    }
    loading.at = now_s + 0.7; if (!loading.sl.p.empty()) solid(loading.cur.o, true);
    unsigned char q[0x40] = {0}; memcpy(q + off(fL, "Cargo"), &loading.cur.o, 8); memcpy(q + off(fL, "CargoSpace"), &loading.space.o, 8); q[off(fL, "bReposition")] = 1;
    api->process_event(pc, fL, q);
}


// ---- unloading: each piece is let go of, taken off the space's list and set down in rows beyond the foot, away from the aircraft ----
static V setDown(int i, double half) {   // the i-th place, in the foot's frame: x along the hull, y away from it; three to a row
    const double s = (std::max)(150.0, 2 * half + 40); return {((i % 3) - 1) * s, 120 + half + (i / 3) * s, 0};
}
struct Unloading { std::vector<Ref> todo; Ref craft, space; Hold ramp; V foot, at_, along, away; double at = 0; int done = 0, total = 0; bool sliding = false; Slide sl; double rot[4] = {0, 0, 0, 1}; } unloading;
static uintptr_t presser(uintptr_t v, V at) {   // the player who stands at the lever: on a guest's press and on a dedicated server it is not this machine's own
    uintptr_t best = playerPC(); double near_ = 1e18; if (oCtlPawn < 0) return best;
    for (uintptr_t c : actorsOf(api->find_object("Class", "MotorTownPlayerController", "/Script/MotorTown"), v)) {
        const uintptr_t p = get<uintptr_t>(c + oCtlPawn); if (!p || !aliveObj(p) || (cVeh && api->is_a(classOf(p), cVeh))) continue;
        const double q = len(vec(p, fLoc) - at); if (q < near_) { near_ = q; best = c; }
    }
    return best;
}
static void startUnloading(uintptr_t v, const Hold& a, Ref space, V foot) {
    unloading = Unloading{}; for (uintptr_t c : inSpace(space.o)) unloading.todo.push_back(refOf(c));
    const V fw = vec(v, fFwd), rt = vec(v, fRight); const bool tail = fabs(a.foot.x) > fabs(a.foot.y) && fabs(a.foot.y) < 1;   // a tail ramp's foot is behind, a side ramp's beside
    unloading.along = tail ? rt : fw; unloading.away = tail ? fw * (a.foot.x < 0 ? -1 : 1) : rt * (a.foot.y < 0 ? -1 : 1);
    unloading.craft = refOf(v); unloading.space = space; unloading.foot = foot; unloading.ramp = a; unloading.total = (int)unloading.todo.size();
    MT_LOG("aircraft: unloading %d piece(s) of %s", unloading.total, objName(classOf(v)).c_str());
}
static void setCargo(uintptr_t c, V at, const double* rot) {   // its last place, told to every machine
    static uintptr_t fM = api->find_object("Function", "MulticastSetActorLocationAndRotation", "MTCargo"); if (!fM) return;
    alignas(16) unsigned char q[0x60] = {0}; memcpy(q + off(fM, "NewLocation"), &at, 24); memcpy(q + off(fM, "NewQuat"), rot, 32); q[off(fM, "Teleport")] = 2; api->process_event(c, fM, q);
}
static void stopUnloading() { if (unloading.sliding && !unloading.todo.empty() && alive(unloading.todo.front())) { setCargo(unloading.todo.front().o, unloading.at_, unloading.rot); solid(unloading.todo.front().o, true); } unloading = Unloading{}; }   // a piece on its way is set down at once
static void unloadTick() {
    if (unloading.todo.empty() || now_s < unloading.at) return;
    if (unloading.sliding) {
        const Ref c = unloading.todo.front(); const bool there = now_s >= unloading.sl.t0 + unloading.sl.secs;
        if (alive(c) && !there) { putCargo(c.o, unloading.sl, slideAt(unloading.sl, now_s)); return; }
        if (alive(c)) { const V at = unloading.at_; setCargo(c.o, at, unloading.rot); solid(c.o, true); cargoSound(c.o, kSetDown, at); MT_LOG("aircraft: %s set down %.0f cm from its place, %zu left in the hold", objName(classOf(c.o)).c_str(), len(vec(c.o, fLoc) - at), alive(unloading.space) ? inSpace(unloading.space.o).size() : 0); }
        unloading.todo.erase(unloading.todo.begin()); unloading.sliding = false; unloading.at = now_s + 0.3; unloading.done++; return;
    }
    if (!alive(unloading.craft) || !alive(unloading.space)) { stopUnloading(); return; }
    const Ref c = unloading.todo.front();
    if (!alive(c)) { unloading.todo.erase(unloading.todo.begin()); return; }
    if (!takeOut(unloading.space.o, c.o)) { MT_LOG("aircraft: unloading does not work with this game version"); unloading = Unloading{}; return; }
    V org, ext; boundsOf(c.o, org, ext);
    const V p = setDown(unloading.done, (std::max)(ext.x, ext.y)); V at = unloading.foot + unloading.along * p.x + unloading.away * p.y; double g; if (groundBelow(unloading.craft.o, at, &g) && fabs(g - at.z) < 100) at.z = g; at.z += ext.z + 3 - (org.z - vec(c.o, fLoc).z);
    const double yaw = atan2(unloading.away.y, unloading.away.x) / 2; unloading.rot[2] = sin(yaw); unloading.rot[3] = cos(yaw);
    Box x; const Ramp r = rampOf(unloading.sl, x, unloading.craft.o, unloading.space.o, unloading.ramp, c.o); unloading.at_ = at;
    slideStart(unloading.sl, wayDown(r, x.mid, toRamp(unloading.sl, at - unloading.sl.d), x.a, x.b)); unloading.sliding = true; solid(c.o, false); cargoSound(c.o, kLift, vec(c.o, fLoc));
}

// ---- the levers ----
static const wchar_t* leverWord(bool busy, bool down, size_t atFoot, size_t inHold) {   // what a press does now; the press itself decides by the same word
    return busy ? L"Stop" : !down ? L"Open ramp" : atFoot ? L"Load cargo" : inHold ? L"Unload cargo" : L"Close ramp";
}
static bool nameLever(uintptr_t door, const wchar_t* word) {   // the prompt over it: the game's own, with this word instead of "Toggle Door"
    static uintptr_t cD = api->find_object("Class", "MTVehicleDoorComponent", "/Script/MotorTown"), cI = api->find_object("Class", "MTInteractableComponent", "/Script/MotorTown"),
                     sP = api->find_object("ScriptStruct", "MTInteractionParams", "/Script/MotorTown"), fT = api->find_object("Function", "Conv_StringToText", "KismetTextLibrary"),
                     tCDO = api->find_object("KismetTextLibrary", "Default__KismetTextLibrary", "/Script/Engine");
    static const int oI = cD ? off(cD, "InteractableComponent") : -1, oP = cI ? off(cI, "InteractionParams") : -1, oC = sP ? off(sP, "CustomName") : -1, oN = cI ? off(cI, "InteractableName") : -1,
                     size = sP ? get<int>(sP + L().struct_child_props + 8) : 0, pS = fT ? off(fT, "InString") : -1, pR = fT ? off(fT, "ReturnValue") : -1;
    if (oI >= 0 && !get<uintptr_t>(door + oI)) return false;   // not begun yet: asked again
    const uintptr_t c = oI >= 0 ? get<uintptr_t>(door + oI) : 0, d = c && oP >= 0 ? get<uintptr_t>(c + oP) : 0; const int n = d ? get<int>(c + oP + 8) : 0;
    auto put = [&](uintptr_t at, const wchar_t* w) {   // a text of its own for every place it goes (the engine counts who holds one)
        alignas(16) unsigned char q[0x80] = {0}; struct { const wchar_t* d; int n, m; } fs{w, (int)wcslen(w) + 1, (int)wcslen(w) + 1};
        memcpy(q + pS, &fs, sizeof fs); api->process_event(tCDO, fT, q); wr(at, q + pR, 16);
    };
    const bool ok = tCDO && pS >= 0 && pR >= 0 && pR <= 0x60 && oC >= 0 && size > oC && size < 0x200 && n > 0 && n < 16;
    if (ok) { for (int i = 0; i < n; i++) put(d + (uintptr_t)size * i + oC, word); if (oN >= 0) put(c + oN, L"Cargo"); }
    MT_LOG("aircraft: lever %s %ls %s", objName(door).c_str(), word, ok ? "is what it says" : "keeps the game's label (its interaction was not found)"); return true;
}
// a press = the lever's door starts either way; every machine sees it. The presser's machine loads (its player stands there and the calls are that
// player's) only where the host does not: the host's machine loads for whoever stands at the lever, and it unloads
static void switchTick() {
    const uintptr_t me = playerPawn(); const bool walking = me && !hud.on && !(cVeh && api->is_a(classOf(me), cVeh));
    for (auto& kv : crafts) {
        Craft& h = kv.second; const Holds& hs = holdsOf(h); if (hs.empty() || !alive(h.v)) continue;
        Doors& d = doorsOf(h); const bool look = walking && now_s >= d.look; if (look) d.look = now_s + 0.4;
        for (size_t i = 0; i < hs.size(); i++) {
            const Hold& a = hs[i]; if (a.sw.empty()) continue;
            uintptr_t lv = 0; for (auto& e : d.all) if (e.second == a.sw && alive(e.first)) lv = e.first.o;
            if (!lv) continue;
            static uintptr_t fCL = api->find_object("Function", "K2_GetComponentLocation", "SceneComponent");
            const uintptr_t m = mainDoor(d, a), l = loader(d, a); if (!a.hasFoot || !m) continue;
            const bool busy = loading.cur.o || !loading.todo.empty() || !unloading.todo.empty(), down = get<uint8_t>((l ? l : m) + oDoorState) == 2;
            const V foot = footOf(h.v.o, a); const bool nearLv = walking && len(vec(me, fLoc) - vec(lv, fCL)) < 500;
            if (look && nearLv) {
                const Ref sp = spaceOf(d, foot); const wchar_t* w = leverWord(busy, down, down ? toLoad(h.v.o, sp, a, foot, me).size() : 0, alive(sp) ? inSpace(sp.o).size() : 0);
                if (w != d.word[i] && nameLever(lv, w)) d.word[i] = w;
            }
            const int st = get<uint8_t>(lv + oDoorState), up = st == 1 || st == 2, was = d.wasSw[i]; d.wasSw[i] = up;
            if (was < 0 || was == up) continue;
            if (busy) { stopLoading(); stopUnloading(); MT_LOG("aircraft: loading stopped by the lever"); continue; }
            if (!down) { const int ms = get<uint8_t>(m + oDoorState); if (nearLv && (ms == 0 || ms == 3 || ms == 4)) toggleDoor(m); continue; }   // the presser's machine asks, once
            const Ref space = spaceOf(d, foot); if (!alive(space)) continue;
            const bool host = authority(h.v.o); const V lvAt = vec(lv, fCL); const uintptr_t pc = host ? presser(h.v.o, lvAt) : playerPC(), pawn = pc ? get<uintptr_t>(pc + oCtlPawn) : 0;
            const auto pieces = toLoad(h.v.o, space, a, foot, pawn ? pawn : h.v.o);
            if (!pieces.empty()) {
                if (host ? !pawn || len(vec(pawn, fLoc) - lvAt) > 500 : !nearLv || hostLoads) continue;
                loading = Loading{}; loading.pc = refOf(pc); if (!host) { loading.asked = true; loading.at = now_s + 2.5; loading.lay = vec(pieces[0], fLoc); } for (uintptr_t c : pieces) loading.todo.push_back(refOf(c));
                loading.total = (int)loading.todo.size(); loading.craft = h.v; loading.space = space; loading.foot = foot; loading.ramp = a; MT_LOG("aircraft: loading %d piece(s) into %s", loading.total, objName(classOf(h.v.o)).c_str());
            } else if (inSpace(space.o).empty()) { if (nearLv) toggleDoor(m); }   // nothing to move: the ramp goes up
            else if (host) startUnloading(h.v.o, a, space, foot);
        }
    }
}
static int kDoorKey = VK_OEM_5;                                      // \ : bound to nothing in the game
static void pilotDoor(Craft& h) {   // the pilot's key, and the warning before take-off
    static double warned = -100; Doors& d = doorsOf(h);
    const bool ground = h.kind == HELI ? h.landed : h.agl < 80 && h.sub <= 0.02;
    if (pressed(kDoorKey)) {
        const V vel = vec(h.v.o, fVel); std::vector<uintptr_t> ms; bool open = false;   // every hold at once: shut if any is open
        for (auto& a : holdsOf(h)) if (const uintptr_t m = mainDoor(d, a)) { ms.push_back(m); const int s = get<uint8_t>(m + oDoorState); open |= s == 1 || s == 2; }
        if (ms.empty()) {}
        else if (!open && ground && len(vel) > 300) tip("Stop first, then open the cargo door", 3, true);
        else { for (uintptr_t m : ms) { const int s = get<uint8_t>(m + oDoorState); if ((s == 1 || s == 2) == open) toggleDoor(m); } tip(open ? "CARGO DOOR SHUTS" : "CARGO DOOR OPENS"); }
    }
    if (now_s - warned > 4 && anyOpen(d, holdsOf(h)) && (h.kind == PLANE ? h.thr > 0.35 || !ground : h.coll > 0.35 && h.landed)) { warned = now_s; tip("A DOOR IS OPEN", 2.5, true); }
}
#ifdef HELI_SELFTEST
static int setDownTest() {   // twelve pieces of any size: no two touch, none nearer to the ramp's foot than its own half
    for (double h : {20.0, 60.0, 130.0}) for (int i = 0; i < 12; i++) { const V a = setDown(i, h); if (a.y - h < 100) return 1; for (int k = 0; k < i; k++) { const V b = setDown(k, h); if (fabs(a.x - b.x) < 2 * h && fabs(a.y - b.y) < 2 * h) return 2; } }
    return 0;
}
static int slideTest() {   // it starts where it lay, passes the ramp's foot and the door, ends in the hold and never jumps
    // the freighter's side ramp, the airliner's belly ramp (its head 28 cm over the hold's floor), the helicopter's tail ramp; pieces from a parcel to a 6 m bundle, from every side of the ramp and off the ramp itself
    for (const Ramp& r : {Ramp{982, 145, 302.3, 300, 20}, Ramp{433, 76, 208.3, 178, -12}, Ramp{730, 378, 150.5, 150, 90}})
        for (double a : {15.0, 30.0, 60.0, 130.0, 300.0}) for (double b : {10.0, 40.0, 100.0}) for (V from : {V{r.foot + 40 + a, 80, b}, V{r.foot - 150, 240 + a, b}, V{r.foot - 150, -40, b}, V{r.foot - 150, 20, rampZ(r, r.foot - 150) + b + 5}}) for (int down = 0; down < 2; down++) {
            if (down && a > r.hinge - r.in - 10) continue;                    // longer than the hold is deep: it never lay in there that way
            Slide s; const bool on = from.z > b + 1; slideStart(s, down ? wayDown(r, {r.in, 300, r.floor + b}, {r.foot + 130 + a, 200, b + 25}, a, b) : wayUp(r, from, a, a, b)); Step was = s.p[0];
            for (int i = 0; i <= 2000; i++) {
                const Step q = slideAt(s, s.t0 + s.secs * i / 2000.0); if (len(q.c - was.c) > 5 || fabs(q.tilt - was.tilt) > 0.1) { printf("slide jump: foot %.0f a %.0f b %.0f from %.0f %.0f %.0f down %d i %d: %.1f %.1f %.1f %.2f -> %.1f %.1f %.1f %.2f\n", r.foot, a, b, from.x, from.y, from.z, down, i, was.c.x, was.c.y, was.c.z, was.tilt, q.c.x, q.c.y, q.c.z, q.tilt); return 1; } was = q;
                const double beg = len(q.c - s.p[0].c), fin = len(q.c - s.p.back().c);
                if (fabs(q.c.y) >= RAMP_HALF + a || beg < 60 || fin < 60 || (!down && !on && q.c.x < r.foot && from.x < r.foot && q.c.z < b + 4)) continue;   // beside the ramp, or not on its way yet
                const double sx = q.c.x + sin(q.tilt) * b, zb = q.c.z - cos(q.tilt) * b, c = cos(q.tilt), k = sin(q.tilt); double low = 1e9;
                for (int j = -20; j <= 20; j++) low = (std::min)(low, zb + k * a * j / 20 - rampZ(r, sx + c * a * j / 20));
                if (low < 0) { printf("slide in the ramp: foot %.0f a %.0f b %.0f from %.0f %.0f %.0f down %d: at %.1f %.1f %.1f tilt %.2f, %.1f\n", r.foot, a, b, from.x, from.y, from.z, down, q.c.x, q.c.y, q.c.z, q.tilt, low); return 2; }                                                   // no part of its underside in the ramp, the ramp's head or the floor
                if (!down && low > 2 * OVER && a < 100 && q.c.x > r.hinge + a + b && q.c.x < r.foot - a - b) { printf("slide flies: foot %.0f a %.0f b %.0f down %d x %.1f: %.1f\n", r.foot, a, b, down, q.c.x, low); return 4; }      // and it lies on the ramp, it does not fly over it
            }
            if (len(was.c - s.p.back().c) > 1e-6 || fabs(was.tilt) > 1e-6) return 5;
        }
    for (double y : {0.0, 70.0, -150.0}) for (double p : {0.0, 33.0, -20.5}) {               // axes to pitch / yaw / roll and back
        const double cy = cos(y * D2R), sy = sin(y * D2R), cp = cos(p * D2R), sp = sin(p * D2R); const V q = rotOf({cp * cy, cp * sy, sp}, {-sp * cy, -sp * sy, cp}); if (fabs(q.x - p) + fabs(q.y - y) + fabs(q.z) > 1e-6) return 6; }
    auto w = [](bool b, bool d, size_t a, size_t n) { return std::wstring(leverWord(b, d, a, n)); };
    const std::map<std::pair<uintptr_t, uintptr_t>, size_t> no{{{1, 5}, 0}, {{1, 6}, 3}};   // kind 5: never; kind 6: no room beside three
    if (offered(no, 1, 5, 0) || offered(no, 1, 6, 3) || !offered(no, 1, 6, 2) || !offered(no, 1, 7, 3) || !offered(no, 2, 5, 0)) return 7;
    return w(0, 0, 3, 3) != L"Open ramp" || w(0, 1, 3, 3) != L"Load cargo" || w(0, 1, 0, 2) != L"Unload cargo" || w(0, 1, 0, 0) != L"Close ramp" || w(1, 1, 1, 1) != L"Stop" ? 3 : 0;
}
static int padTest() {   // air26: the pad's top is the ramp's drawn top, hinge to foot, on all three ramps; what lies on it is seen, what lies beside, under or high over it is not
    for (const Ramp& r : {Ramp{982, 145, 302.3, 300, 20}, Ramp{433, 76, 208.3, 178, -12}, Ramp{730, 378, 150.5, 150, 90}}) {
        const PadAt p = padOpen(r); const double c = cos(p.pitch * D2R), k = sin(p.pitch * D2R);
        for (double t : {-1.0, 0.0, 1.0}) { const double x = p.x + c * p.half * t - k * PAD, z = p.z + k * p.half * t + c * PAD, want = r.head + (RAMP_TOP - r.head) * (t + 1) / 2; if (fabs(x - (r.hinge + (r.foot - r.hinge) * (t + 1) / 2)) > 0.01 || fabs(z - want) > 0.01) return 1; }
        std::vector<std::pair<double, double>> t; for (int i = 0; i <= 50; i++) t.push_back({r.hinge + (r.foot - r.hinge) * i / 50, r.head + (RAMP_TOP - r.head) * i / 50}); const PadAt g = padAlong(t); if (fabs(g.x - p.x) + fabs(g.z - p.z) + fabs(g.pitch - p.pitch) + fabs(g.half - p.half) > 0.01) return 5;
        const double s = (r.hinge + r.foot) / 2; const Step q = lieOn(r, s, 47, 23);
        const double up = 23 * cos(q.tilt) + 47 * fabs(sin(q.tilt)), al = 47 * cos(q.tilt) + 23 * fabs(sin(q.tilt));   // its bounds as they stand tilted
        if (lies(r, {al, 47, up, q.c}, 60) != PAD_ON || lies(r, {47, 47, 23, {s, 0, rampZ(r, s) - 5}}, 60) != PAD_IN || lies(r, {47, 47, 23, {s, 200, q.c.z}}, 60) != PAD_CLEAR || lies(r, {47, 47, 23, {s, 0, rampZ(r, s) + 120}}, 60) != PAD_CLEAR || lies(r, {47, 47, 23, {r.foot + 60, 0, 23}}, 60) != PAD_CLEAR) return 2;
        if (rampZ(r, r.hinge) - 23 > 60 && lies(r, {20, 20, 10, {r.hinge + 25, 0, 10}}, 60) != PAD_CLEAR) return 3;          // on the ground under the ramp's head
    }
    {
        Ramp r{}; r.foot = 700; r.hinge = 380; r.head = 220;
        if (!padSane(padOpen(r), r) || !padSane(padShut(380, 130, 180), r) || padSane(padShut(1136502, 130, 180), r) || padSane(padShut(-1136502, 130, 180), r) || padSane(padShut(380, 21990, 180), r) || padSane(padShut(NAN, 130, 180), r)) return true;
        if (!padThere(446, 446) || !padThere(446, 500) || padThere(446, 1136512) || padThere(1136512, 1136512) || padThere(446, NAN) || padThere(446, 0)) return true;
    }
    {   // air29: held at first, let go, flown, then set down elsewhere; a pad only once the body is loose and stays where it is
        PadWake w; bool dr; const V p{1000, 0, 0}, q{900000, 0, 0};
        if (w.ready(false, V{}, 0, 0, &dr) || !dr || w.ready(false, p, 0, 5, &dr) || w.ready(true, p, 0, 5.02, &dr) || !dr || w.ready(true, p, 0, 5.08, &dr) || dr || !w.ready(true, p, 0, 5.13, &dr) || dr) return true;
        if (!w.ready(true, V{1000, 800, 0}, 8000, 5.2, &dr) || dr || w.ready(true, q, 0, 5.3, &dr) || !dr || !w.ready(true, q, 0, 5.45, &dr) || dr || w.ready(false, q, 0, 6, &dr) || !dr) return true;
    }
    return keepOut(3, 0, true) != 1 || keepOut(2, -1, true) != 0 || keepOut(1, -1, true) != 0 || keepOut(2, -1, false) != -1 || keepOut(0, 1, true) != 1 ? 4 : 0;
}
static int doorTest() {   // the main door and the ramp from every press, 60 steps a second: never a moving door against an unfolded ramp for longer than a frame, and both ends reached
    double m = 0, l = 0; int ms = 0, ls = 0, wm = 0, wl = 0; bool saw = false;
    auto run = [&](double secs) { for (int i = 0; i < secs * 60; i++) {
        const auto c = doorOrder(wm, ms, wl, ls); wm = ms; wl = ls; if (c.first) ms = c.first > 0 ? 1 : 3; if (c.second) ls = c.second > 0 ? 1 : 3;
        if (ms == 1 && (m += 1 / 180.0) >= 1) m = 1, ms = 2; if (ms == 3 && (m -= 1 / 180.0) <= 0) m = 0, ms = 0;
        if (ls == 1 && (l += 1 / 420.0) >= 1) l = 1, ls = 2; if (ls == 3 && (l -= 1 / 420.0) <= 0) l = 0, ls = 0;
        if (l > 0 && m < 0.97) return false; saw |= l >= 1; } return true; };
    ms = 1; if (!run(12) || m != 1 || l != 1) return 1;                 // pressed: door up, ramp out
    ms = 3; if (!run(14) || m != 0 || l != 0) return 2;                 // pressed again: ramp in, door shut
    ms = 1; if (!run(6)) return 3; ms = 3; if (!run(14) || m != 0 || l != 0) return 4;   // changed their mind half way
    ms = 1; if (!run(12)) return 5; ls = 3; if (!run(14) || m != 0 || l != 0) return 6;  // the ramp itself told to fold: shuts too
    ls = 1; if (!run(14) || m != 1 || l != 1) return 8; ms = 3; if (!run(14)) return 9;  // the folded ramp pressed from inside: the door goes up, then the ramp folds out
    return saw ? 0 : 7;
}
#endif
