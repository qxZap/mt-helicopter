// heli_probe.hpp -- the harness's commands that look at doors, cargo and the cabin (plugins\air_probe.cmd, see probeTick); included by heli.hpp, namespace heli. Never in the shipped framework.
//   VSTATE <word>            doors, holds, lever words, utility slots, winches (place and tilt), speed over the ground, where the player stands in it
//   DOOR <word> <component>  ServerToggleDoor, what the interact key sends (a lever is a door too)
//   PIN <word> x y z yaw p   stands the player at x y z of the aircraft (cm), looking `yaw` / `p` deg against its nose
//   FETCH <word> n           the n nearest loose small pieces of cargo, set down at the first hold's foot
//   STOCK <word> n [kg]      n new pieces of air freight (SmallBox class) spread on the ground at the first hold's foot; n 0 = all of them gone again. Send it until the log says so: the class loads first
//   TAKEOFF                 the plane we sit in: full power, nose up at 1.1 x stall, straight ahead; says how long the run was
//   FLY x y alt kmh         ... towards that point (cm), alt m over the sea; says when it is there
//   LAND x y yaw            ... onto the runway that begins there: 3 deg down, flare, brakes; says how it went. AUTO OFF = hands off. All three press the pilot's own keys
//   SIT <word> <SeatName>   the player into that seat (what the game sends for a passenger seat)
//   GARAGE                  is the nearest garage open to what the player sits in
//   GOTO <class word> x y z  the player beside the first actor of that class, in its own frame
static uintptr_t craftBy(const char* w) { const uintptr_t me = playerPawn(); return !*w && me && crafts.count(me) ? me : nearestCraft(w, nullptr); }
static V compAxis(uintptr_t c, const char* n) { const uintptr_t f = api->find_object("Function", n, "SceneComponent"); return f ? vec(c, f) : V{}; }
// the test pilot (offline: selftest "test pilot"). Sticks as shares of a held key; the caller turns them into taps
enum { AP_OFF, AP_TAKEOFF, AP_FLY, AP_LAND };
struct Pilot { int mode = AP_OFF; double x = 0, y = 0, alt = 0, kmh = 0, yaw = 0, thr = 0, sum = 0; bool down = false, there = false, off = false; };
struct Sticks { double ail = 0, elev = 0; bool brake = false; };
static const double kDeckAlt = 5.05;      // m over the sea: the runway
static Sticks pilot(Pilot& a, const Profile& P, V at, V vel, V f, double ias, double bank, double alt /* m over the sea */, bool ground, double flap, double dt) {
    Sticks s; const double vs = P.vs * (1 - 0.24 * flap), gs = hypot(vel.x, vel.y), own = (gs > 1500 && !ground ? atan2(vel.y, vel.x) : atan2(f.y, f.x)) / D2R, lag = 0.1 + P.ctlLag + P.inertia;
    const double c = cos(a.yaw * D2R), k = sin(a.yaw * D2R), past = (at.x - a.x) * c + (at.y - a.y) * k;      // cm along the runway from its beginning
    double tx = a.x, ty = a.y, wantVz = 0, kmh = a.kmh;
    if (a.mode == AP_TAKEOFF) { a.thr = 1; if (ias > 1.1 * vs && alt < kDeckAlt + 12) s.elev = 1; wantVz = 5; tx = at.x + c * 1e5; ty = at.y + k * 1e5; }
    else if (a.mode == AP_FLY) { a.there |= hypot(tx - at.x, ty - at.y) < 40000; wantVz = clampd((a.alt - alt) * 0.2, -9, 9); }
    else { tx = a.x + c * (past + 60000); ty = a.y + k * (past + 60000); kmh = 1.5 * vs; const double agl = alt - kDeckAlt;
        wantVz = agl < 7 ? -0.6 - 0.25 * agl : clampd((tan(3 * D2R) * (8000 - past) / 100 - agl) * 0.15 - tan(3 * D2R) * gs / 100, -9, 3); a.down |= ground; }
    if (a.mode != AP_TAKEOFF) a.thr = a.mode == AP_LAND && (a.down || alt - kDeckAlt < P.vs * 0.05) ? 0 : clampd(a.thr + (kmh - ias) * 0.004 * dt * 10 - 0, 0.05, 1);
    const double e = wrap180(atan2(ty - at.y, tx - at.x) / D2R - own);
    a.sum = fabs(e) < 8 && !ground ? clampd(a.sum + e * 0.1 * dt, -8, 8) : 0;      // the wings settle level by themselves and eat a small bank: what is left over adds up
    if (ground) { s.ail = clampd(e / 12, -1, 1); s.brake = a.down; if (a.mode != AP_TAKEOFF) s.elev = 0; return s; }
    s.ail = clampd((clampd((e + a.sum) * 2.2 / lag, -25, 25) - bank) / (P.rollRate * lag), -1, 1);
    if (!s.elev) s.elev = clampd((wantVz - vel.z / 100) / (std::max)(gs / 100, 20.0) / D2R / (P.pitchRate * lag) * (a.mode == AP_LAND && alt - kDeckAlt < 7 ? 3 : 1.4), -1, 1);
    return s;
}
static Pilot ap;
static void pilotTick() {
    static double last = 0; const double dt = clampd(now_s - last, 0, 0.1); last = now_s; const uintptr_t me = ap.mode ? playerPawn() : 0; if (!me) return;
    auto it = crafts.find(me); if (it == crafts.end() || it->second.kind != PLANE || !it->second.pf) { ap.mode = AP_OFF; return; }
    Craft& h = it->second; const V at = vec(me, fLoc), vel = vec(me, fVel), f = vec(me, fFwd); const bool ground = h.agl < 60, was = ap.down; static V from; static double t0 = 0; static bool rolling = false; if (ap.mode != AP_TAKEOFF) rolling = false;
    if (ap.mode == AP_TAKEOFF && !rolling && !ap.off) { rolling = true; from = at; t0 = now_s; }
    const Sticks s = pilot(ap, *h.pf, at, vel, f, hud.ias, hud.bank, hud.altSea, ground, h.flap, dt); h.thr = ap.thr;
    if (rolling && !ground) { rolling = false; ap.off = true; MT_LOG("PROBE TAKEOFF: %s of %.0f kg, flaps %.1f, off the ground after %.0f m and %.1f s at %.0f km/h (stall %.0f)", hud.name.c_str(), hud.mass, h.flap, len(at - from) / 100, now_s - t0, hud.ias, h.pf->vs * (1 - 0.24 * h.flap) * sqrt(wingLoad((std::max)(1.0, hud.mass / h.m0)))); }
    const double c = cos(ap.yaw * D2R), k = sin(ap.yaw * D2R), past = ((at.x - ap.x) * c + (at.y - ap.y) * k) / 100, side = ((at.y - ap.y) * c - (at.x - ap.x) * k) / 100;
    if (ap.mode == AP_LAND && ap.down && !was) MT_LOG("PROBE LAND: down %.0f m past the runway's beginning, %.1f m off its middle, %.0f km/h, vz %.1f m/s, %.0f kg", past, side, hud.ias, vel.z / 100, hud.mass);
    if (ap.mode == AP_LAND && ap.down && len(vel) < 100) { MT_LOG("PROBE LAND: stopped %.0f m past the runway's beginning, %.1f m off its middle", past, side); ap.mode = AP_OFF; return; }
    if (ap.mode == AP_FLY) { static bool said = false; if (!ap.there) said = false; else if (!said) { said = true; MT_LOG("PROBE FLY: there"); } }
    const double ph = fmod(now_s, 0.15) / 0.15; const auto tap = [&](double v, int plus, int minus) { if (fabs(v) > 0.03 && ph < fabs(v)) probeHeld[v > 0 ? plus : minus] = now_s + 0.022; };
    tap(s.ail, 'D', 'A'); tap(s.elev, 'S', 'W'); if (s.brake) probeHeld[VK_SPACE] = now_s + 0.05;
}
static const Hold& usedHold(Craft& h) { const Holds& a = holdsOf(h); for (const Hold& q : a) if (mainDoor(doorsOf(h), q)) return q; return a[0]; }      // the freighter shares the airliner's section: its only real hold is the third
static bool probeMore(const std::string& c, const char* line) {
    char w[64] = {0}, n[64] = {0}; double x = 0, y = 0, z = 0, a = 0, p = 0; const uintptr_t me = playerPawn(), pc = playerPC();
    if (c == "GOTO" && sscanf(line, "%*s %63s %lf %lf %lf", w, &x, &y, &z) == 4) {
        for (int i = 0, k = api->num_objects(); i < k; i++) { const uintptr_t o = api->object(i); if (!o || isCDO(o) || !aliveObj(o) || lower(objName(classOf(o))) != lower(w)) continue;
            const V at = vec(o, fLoc) + vec(o, fFwd) * x + vec(o, fRight) * y + V{0, 0, z}; if (me) setActorLoc(me, at); MT_LOG("PROBE GOTO %s at %.0f %.0f %.0f", w, at.x, at.y, at.z); return true; }
        MT_LOG("PROBE GOTO: no %s", w); return true;
    }
    if (c == "TAKEOFF" || c == "FLY" || c == "LAND" || c == "AUTO") {
        const V f = me ? vec(me, fFwd) : V{1, 0, 0}, at = me ? vec(me, fLoc) : V{}; Pilot q; q.thr = me && crafts.count(me) ? crafts[me].thr : 0;
        if (c == "TAKEOFF") q.mode = AP_TAKEOFF, q.x = at.x, q.y = at.y, q.yaw = atan2(f.y, f.x) / D2R;
        else if (c == "FLY" && sscanf(line, "%*s %lf %lf %lf %lf", &q.x, &q.y, &q.alt, &q.kmh) == 4) q.mode = AP_FLY;
        else if (c == "LAND" && sscanf(line, "%*s %lf %lf %lf", &q.x, &q.y, &q.yaw) == 3) q.mode = AP_LAND;
        ap = q; return true;
    }
    if (c == "FLAPS" && sscanf(line, "%*s %lf", &x) == 1) { if (me && crafts.count(me)) crafts[me].flapSet = clampd(x, 0, 1); return true; }
    if (c == "GARAGE") {   // the nearest garage: would driving in work for whoever sits where the player sits now?  (garage_rule.hpp switches its box off)
        static uintptr_t cG = api->find_object("Class", "MTGarageActor", "/Script/MotorTown"), fC = api->find_object("Function", "GetCollisionEnabled", "PrimitiveComponent"); uintptr_t g = 0; double bd = 1e18;
        if (me && cG) for (uintptr_t o : actorsOf(cG, me)) { const double d = len(vec(o, fLoc) - vec(me, fLoc)); if (d < bd) { bd = d; g = o; } }
        const int o = g ? off(classOf(g), "InteractionCube") : -1; const uintptr_t b = o >= 0 ? get<uintptr_t>(g + o) : 0; alignas(16) unsigned char q[16] = {0}; if (b && fC) api->process_event(b, fC, q);
        MT_LOG("PROBE GARAGE %s, %.0f m from %s: %s", g ? objName(g).c_str() : "none", bd / 100, me ? objName(classOf(me)).c_str() : "nobody", !b ? "no box" : q[off(fC, "ReturnValue")] ? "OPEN" : "SHUT"); return true;
    }
    if (c != "VSTATE" && c != "DOOR" && c != "PIN" && c != "FETCH" && c != "STOCK" && c != "SIT") return false;
    sscanf(line, "%*s %63s", w); const uintptr_t v = craftBy(w); if (!v) { MT_LOG("PROBE %s: no %s", c.c_str(), w); return true; }
    Craft& h = crafts[v]; Doors& d = doorsOf(h);
    if (c == "DOOR" && sscanf(line, "%*s %*s %63s", n) == 1) { const std::string s = n; for (auto& e : d.all) if (alive(e.first) && objName(e.first.o) == s) { toggleDoor(e.first.o); return true; } MT_LOG("PROBE DOOR: no %s", n); }
    if (c == "PIN" && sscanf(line, "%*s %*s %lf %lf %lf %lf %lf", &x, &y, &z, &a, &p) == 5 && me) {
        standIn(me, v, {x, y, z}); static uintptr_t f = api->find_object("Function", "SetControlRotation", "Controller"); const V fw = vec(v, fFwd); const double r[3] = {p, atan2(fw.y, fw.x) / D2R + a, 0};
        if (f && pc) { alignas(16) unsigned char q[0x40] = {0}; memcpy(q + off(f, "NewRotation"), r, 24); api->process_event(pc, f, q); }
    }
    if (c == "SIT" && sscanf(line, "%*s %*s %63s", n) == 1 && fEnterSeat && pc) {
        wchar_t s[64]; int k = 0; for (; n[k] && k < 63; k++) s[k] = (wchar_t)n[k]; s[k] = 0; struct { const wchar_t* d; int num, max; } fs = {s, k + 1, k + 1};
        alignas(16) unsigned char q[0x60] = {0}; memcpy(q + off(fEnterSeat, "Vehicle"), &v, 8); memcpy(q + off(fEnterSeat, "SeatName"), &fs, sizeof fs); api->process_event(pc, fEnterSeat, q); MT_LOG("PROBE SIT %s", n);
    }
    if (c == "FETCH" && !holdsOf(h).empty()) {
        static uintptr_t cC = api->find_object("Class", "MTCargo", "/Script/MotorTown"), fB = api->find_object("Function", "GetActorBounds", "Actor"); looseAt(V{}, 1, v); int want = 3, got = 0; sscanf(line, "%*s %*s %d", &want);
        const Hold& a0 = usedHold(h); const V foot = footOf(v, a0); std::vector<std::pair<double, uintptr_t>> all;
        for (uintptr_t q : actorsOf(cC, v)) if (!get<uintptr_t>(q + oDrop) && !get<uintptr_t>(q + oStrap) && !get<uintptr_t>(q + oCar)) all.push_back({len(vec(q, fLoc) - foot), q});
        std::sort(all.begin(), all.end()); MT_LOG("PROBE FETCH: %zu loose pieces in the world", all.size());
        for (auto& e : all) { if (got >= want) break; V o, x_; alignas(16) unsigned char q[0x60] = {0}; api->process_event(e.second, fB, q); memcpy(&o, q + off(fB, "Origin"), 24); memcpy(&x_, q + off(fB, "BoxExtent"), 24); if ((std::max)({x_.x, x_.y, x_.z}) > 70) continue;
            const double rot[4] = {0, 0, 0, 1}; setCargo(e.second, foot + vec(v, fRight) * (140.0 * (got - want / 2)) + V{0, 0, x_.z + 20}, rot); MT_LOG("PROBE FETCH %s from %.0f m", objName(classOf(e.second)).c_str(), e.first / 100); got++; }
    }
    if (c == "STOCK" && !holdsOf(h).empty() && me) {
        static std::vector<Ref> made; static const std::wstring path = L"/Game/Objects/Mission/Delivery/SmallBox.SmallBox_C"; int num = 0; double kg = 0; sscanf(line, "%*s %*s %d %lf", &num, &kg);
        static uintptr_t cC = api->find_object("Class", "MTCargo", "/Script/MotorTown"), fK = api->find_object("Function", "OnRep_CargoKey", "MTCargo"), fW = api->find_object("Function", "OnRep_Weight", "MTCargo"), fD = api->find_object("Function", "K2_DestroyActor", "Actor");
        static const int oK = cC ? off(cC, "Net_CargoKey") : -1, oW = cC ? off(cC, "Net_Weight") : -1; static const int nK = api->name_index("AirMail");
        if (!num) { int k = 0; for (auto& e : made) if (alive(e) && fD) { api->process_event(e.o, fD, nullptr); k++; } made.clear(); MT_LOG("PROBE STOCK: %d pieces removed", k); return true; }
        const uintptr_t cls = softload::ready(me, {path}) ? softload::resident(path) : 0; if (!cls || !gBegin || !gFinish || !gStatics || oK < 0 || nK <= 0) { MT_LOG("PROBE STOCK: not ready yet"); return true; }
        const Hold& a0 = usedHold(h); const V foot = footOf(v, a0), fw = vec(v, fFwd), rt = vec(v, fRight); int got = 0;
        for (int i = 0; i < num; i++) {      // rows of eight, a metre apart, in front of the ramp
            const V at = foot + fw * (100.0 * (i % 8 - 3.5)) + rt * ((a0.foot.y < 0 ? -1 : 1) * 100.0 * (i / 8)) + V{0, 0, 60}; alignas(16) unsigned char t[96] = {0}, q[0xA0] = {0}, e[0x80] = {0};
            const double rot[4] = {0, 0, 0, 1}, one[3] = {1, 1, 1}; memcpy(t, rot, 32); memcpy(t + 32, &at, 24); memcpy(t + 64, one, 24); memcpy(q, &me, 8); memcpy(q + 8, &cls, 8); memcpy(q + 16, t, 96); q[112] = 1;
            api->process_event(gStatics, gBegin, q); uintptr_t a = 0; memcpy(&a, q + 136, 8); if (!a) continue;
            const uint32_t key[2] = {(uint32_t)nK, 0}; wr(a + oK, key, 8); if (kg > 0 && oW >= 0) { const float w = (float)kg; wr(a + oW, &w, 4); }
            memcpy(e, &a, 8); memcpy(e + 16, t, 96); api->process_event(gStatics, gFinish, e); if (fK) api->process_event(a, fK, nullptr); if (fW && kg > 0) api->process_event(a, fW, nullptr);
            made.push_back(refOf(a)); got++;
        }
        MT_LOG("PROBE STOCK: %d pieces of %.0f kg at the foot", got, kg);
    }
    if (c == "VSTATE") {
        const V vel = vec(v, fVel), at = vec(v, fLoc), b = me ? bodyOf(v, vec(me, fLoc)) : V{}; const uintptr_t was = me;
        MT_LOG("PROBE VSTATE %s at %.0f %.0f %.0f, %.1f km/h over the ground, vz %.0f, wind %.1f m/s, left %d, coll %.2f thr %.2f; player %s at %.0f %.0f %.0f in it", objName(classOf(v)).c_str(), at.x, at.y, at.z, len(V{vel.x, vel.y, 0}) * 0.036, vel.z, len(windAt(at, now_s)) / 100, h.left, h.coll, h.thr, was ? objName(classOf(was)).c_str() : "-", b.x, b.y, b.z);
        std::string s; for (auto& e : d.all) s += objName(e.first.o) + "=" + std::to_string(doorState(e.first)) + " "; MT_LOG("PROBE doors %s", s.c_str());
        for (size_t i = 0; i < holdsOf(h).size(); i++) { const Hold& q = holdsOf(h)[i]; if (!mainDoor(d, q)) continue; const V foot = footOf(v, q); const Ref sp = spaceOf(d, foot); MT_LOG("PROBE hold %zu: lever says %ls, %zu at the foot, %zu inside", i, d.word[i] ? d.word[i] : L"-", looseAt(foot, q.range, v).size(), alive(sp) ? inSpace(sp.o).size() : 0); }
        int util = 0; const V up = vec(v, fUp), fw = vec(v, fFwd);
        for (int i = 0, k = api->num_objects(); i < k; i++) { const uintptr_t o = api->object(i); if (!o || outerOf(o) != v || !aliveObj(o)) continue; const std::string cn = objName(classOf(o)), on = objName(o);
            if (cn == "MTVehicleUtilitySlotComponent") util++;
            else if (cn.find("Winch") != std::string::npos || on.find("WinchHold") == 0) { static uintptr_t cSc = api->find_object("Class", "SceneComponent", "/Script/Engine"); if (!api->is_a(classOf(o), cSc)) continue; const V l = bodyOf(v, vec(o, fCompLoc)), u = compAxis(o, "GetUpVector"), f = compAxis(o, "GetForwardVector");
                MT_LOG("PROBE winch %s (%s) at %.0f %.0f %.0f, up tilted %.1f deg, faces %.1f deg off the nose, %.0f cm from the player", on.c_str(), cn.c_str(), l.x, l.y, l.z, acos(clampd(dot(u, up), -1, 1)) / D2R, acos(clampd(dot(f, fw), -1, 1)) / D2R, len(l - b)); } }
        MT_LOG("PROBE utility slots %d", util);
    }
    return true;
}
