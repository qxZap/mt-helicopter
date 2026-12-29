// flight_test.hpp -- the framework's offline checks (HELI_SELFTEST only, included by heli.hpp after the flight simulation): the data files' parser, parts that were
// modelled turned, needles, and every plane of the given folder flown by the same tests as ours, with a take-off from the water for those that float on hulls.
namespace flight {
static int waterRun(const Profile& P) {
    const double m = P.floats * 1000 * 0.45, dt = 1.0 / 60; const Band b{P.band[0], P.band[1]};      // half immersed at rest
    SimState s; s.z = -(b.z0 + 0.45 * (b.z1 - b.z0)); double el = 0, up = 0, vmax = 0;
    for (double t = 0; t < 90 && !up; t += dt) {
        const double sub = subOf(b, V{0, 0, s.z}, s.u, 0), sp = len(s.vel);
        el += ((sp * 0.036 > P.vs * 1.15 ? 0.6 : 0) - el) * 4 * dt;
        PlaneIn I; I.va = I.vel = s.vel; I.f = s.f; I.r = s.r; I.u = s.u; I.elev = el; I.power = clampd(t / 3, 0, 1); I.sub = sub; I.t = t;
        const PlaneOut o = onFloats(P, sub) ? floatCore(P, I) : planeCore(P, I); const WaterOut w = waterForces(P.floats, m, sub, s.vel, s.f, s.u, s.om, dt, P.hullDrag);
        s.vel = s.vel + (o.acc + V{0, 0, -G}) * dt + w.dv; s.om = s.om + planeTurn(o, s.f, s.r, s.u, s.om, dt) + w.dw;
        s.f = unit(s.f + cross(s.om, s.f) * dt); s.r = unit(s.r + cross(s.om, s.r) * dt - s.f * dot(s.r, s.f)); s.u = cross(s.f, s.r); s.z += s.vel.z * dt; vmax = (std::max)(vmax, sp * 0.036);
        if (s.z + b.z0 > 1500) up = t;
        if (!finite3(s.vel) || !finite3(s.f)) return 1;
    }
    printf("%s: off the water after %.0f s (fastest %.0f km/h, stall %.0f)\n", P.sec.c_str(), up, vmax, P.vs);
    return up > 3 && up < 60 ? 0 : 1;
}
static int selfTest(const char* dir) {
    for (double p : {-90.0, -45.7, 2.5, 89.8}) for (double y : {90.0, -90.0}) for (double to : {-150.0, -20.0, 0.0, 77.0, 170.0}) {   // a needle ends where the dial says, whatever it was modelled at
        const Q4 rest = quatOf(p, y, y); const V x = axisX(rest); const double by = to - atan2(x.y, x.z) / D2R;
        double r[3]; rotOf(mul({sin(-by * D2R / 2), 0, 0, cos(by * D2R / 2)}, rest), r); const V n = axisX(quatOf(r[0], r[1], r[2]));
        if (len(n - V{0, sin(to * D2R), cos(to * D2R)}) > 0.02) { printf("needle %.0f %.0f to %.0f: %.2f %.2f %.2f\n", p, y, to, n.x, n.y, n.z); return 1; }
    }
    { double r[3]; rotOf(mul(quatOf(13.7, 0, 0), quatOf(0, 25, 0)), r); const V x = axisX(quatOf(r[0], r[1], r[2])); const double up = x.z / sin(13.7 * D2R); if (fabs(up - cos(25 * D2R)) > 1e-6) return 2; }   // a raked rudder turns about its own hinge
    Profile::Needle n; if (!needleOf("Needle_A ias 40:-153 200:149", n) || n.rel || fabs(onDial(n.at, 120) + 2) > 1e-9 || onDial(n.at, 0) != -153 || needleOf("Needle_A ias 40:1 40:2", n) || !needleOf("~B bank -1:0 1:5", n) || !n.rel || n.comp != "B") return 3;
    Profile::Widget w; if (!widgetOf("V_X text ias %.0f km/h", w) || w.fmt != L"%.0f km/h" || !widgetOf("M map 0.1 1 2 3 4", w) || w.n.size() != 5 || widgetOf("M map 1", w) || widgetOf("V_X text ias", w)) return 4;
    { char side; if (roleOf("MainRotorReverse", side) != R_MAIN || side != 'e' || roleOf("MainRotor", side) != R_MAIN || side == 'e' || roleOf("BlurRotor", side) != R_BLUR || side != 'r' || roleOf("FlaperonL", side) != R_FLAPERON || side != 'L' || roleOf("FlapR", side) != R_FLAP) return 5; }
    if (!dir) return 0;
    if (heliVars.empty()) heliVars = {{L"LiftMax", &kLiftMax}, {L"MainRpm", &kMainRpm}};
    { std::wstring d; for (const char* c = dir; *c; c++) d += (wchar_t)(unsigned char)*c; readAll(d); }
    std::vector<Profile> planes; int bad = 0;
    for (auto& p : profiles) {
        printf("[%s] %s, %zu parts, %zu needles, %zu widgets\n", p.sec.c_str(), p.heli ? "helicopter" : "plane", p.alias.size(), p.needles.size(), p.widgets.size());
        for (auto& a : p.alias) { char side; if (!roleOf(a.second, side)) { printf("  %s: %s is not a part name\n", a.first.c_str(), a.second.c_str()); bad++; } }
        if (!p.heli) planes.push_back(p);
        if (!p.heli && p.hullDrag < 1) bad += waterRun(p);
    }
    printf("%zu places, %zu decks\n", places.size(), deckSets.size());
    if (profiles.empty() || bad) return 6;
    return flightTest(nullptr, planes) ? 7 : 0;
}
}  // namespace flight
