// heli_water.hpp (29 Dec 2026, air33) -- aircraft meeting the water, part by part. Included by heli.hpp inside namespace heli.
// The user: a fast plane "is producing normal wakes instead of actual wakes depending on its shape, and it's not producing a water splash
// around because of the impact". Every part that can touch (keel stations measured from the body meshes, wing tips, tail, each wheel or
// float, blades) is looked at on its own: its speed into the water makes the splash, its own width the track, its own plate pressure the
// force. Splashes and tracks are worked out on every machine from the aircraft's motion as it is replicated anyway; nothing new is sent.
struct HullSt { double x, a, b, c; };                                     // station: keel z, half beam, top z; wing tip / tail tip: |y|, z, chord
struct HullShape { const char* sec; HullSt st[7]; HullSt wing, tail; };
static const HullShape kHulls[] = {
#include "heli_hull.inc"
};
enum { C_BELLY, C_WING, C_TAIL, C_WHEEL };
struct Contact { V rel; double depth = -1e9, hw = 0, dl = 0; int kind = 0, id = 0; bool nose = false; double lat = 0; V n; };   // rel: world axes from the actor's origin; lat: to the right; n: the way its underside faces, turned round (0 = the aircraft's up)
static double rhoHalf() { return 0.5e-3; }                                // half the water's density, kg/cm3
static double wetHalf(double hw, double d) { return d <= 0 ? 0 : d >= hw ? hw : sqrt(2 * d * hw - d * d); }   // a round belly: narrow where it only just touches

static const HullShape* shapeOf(const Craft& h) {
    const std::string sec = h.kind == HELI ? (h.hp->data ? h.hp->sec : "Heli") : h.pf ? h.pf->sec : "";
    for (auto& s : kHulls) if (sec == s.sec) return &s;
    return nullptr;
}
static void hullContacts(const HullShape& s, const V& f, const V& r, const V& u, std::vector<Contact>& out) {
    const bool over = u.z < 0;                                            // on its back it lands on its roof
    for (int i = 0; i < 7; i++) { Contact c; c.rel = f * s.st[i].x + u * (over ? s.st[i].c : s.st[i].a); c.hw = s.st[i].b; c.dl = s.st[1].x - s.st[0].x; c.kind = C_BELLY; c.id = i; c.nose = i == 6;
        const int a = (std::max)(i - 1, 0), b = (std::min)(i + 1, 6); const double rise = clampd((over ? s.st[a].c - s.st[b].c : s.st[b].a - s.st[a].a) / (s.st[b].x - s.st[a].x), -0.5, 0.5);
        c.n = unit((over ? u * -1 : u) - f * rise); out.push_back(c); }                       // a keel that rises to the nose rides up like a ski
    for (int k = -1; k <= 1; k += 2) {
        if (s.wing.a > 0) { Contact c; c.lat = k * s.wing.a; c.rel = f * s.wing.x + r * c.lat + u * s.wing.b; c.hw = s.wing.c / 2; c.dl = s.wing.c; c.kind = C_WING; c.id = 8 + (k > 0); out.push_back(c); }
        if (s.tail.a > 0) { Contact c; c.lat = k * s.tail.a; c.rel = f * s.tail.x + r * c.lat + u * s.tail.b; c.hw = s.tail.c / 2; c.dl = s.tail.c; c.kind = C_TAIL; c.id = 10 + (k > 0); out.push_back(c); }
    }
}
// where every part is, and how deep under the drawn water
static void contactsOf(const Craft& h, const V& loc, const V& f, const V& r, const V& u, std::vector<Contact>& out) {
    out.clear();
    if (const HullShape* s = shapeOf(h)) hullContacts(*s, f, r, u, out);
    else {   // shortcut: an aircraft from somebody's own file has no measured hull, three stations from its watertight band stand in; measure it with hull_points.py if it should look right
        const Band b = bandOf(h);
        for (int i = 0; i < 3; i++) { Contact c; c.rel = f * (250.0 * (i - 1)) + u * (u.z < 0 ? b.z1 : b.z0); c.hw = (b.z1 - b.z0) / 3; c.dl = 250; c.kind = C_BELLY; c.id = i; c.nose = i == 2; out.push_back(c); }
    }
    int n = 12;
    if (!h.hasGear || gearLegs(h.gearT) > 0.5) for (auto& p : h.parts) if (p.role == R_WHEEL && n < 20 && alive(p.c) && fCompLoc) {
        Contact c; c.rel = vec(p.c.o, fCompLoc) - loc + V{0, 0, -(p.radius > 0 ? p.radius : 32)}; c.hw = 18; c.dl = 60; c.kind = C_WHEEL; c.id = n++; c.lat = dot(c.rel, r);
        if (finite3(c.rel) && len(c.rel) < 4000) out.push_back(c);
    }
    for (auto& c : out) c.depth = seaAt(loc + c.rel) - (loc.z + c.rel.z);
}

// ---- forces ----
// A wetted plate pushes back with 1/2 rho C A |v| vn. Flat and fast that is lift: the belly planes or skips off with little lost speed.
// Steep, vn is nearly all of the speed: the same plate stops it hard. The nose and whatever is dragged edge on add their own drag, and each
// force acts where its part is, so one wheel, one float or a wing tip turns the aircraft.
static WaterOut partForces(const std::vector<Contact>& cs, const V& vel, const V& om, const V& f, const V& u, const V& com, double m, double dt) {
    WaterOut w;
    int wet = 0; double x0 = 0, x1 = 0, lead = -1e9;                     // lead: the front edge of the wetted belly, where a planing hull carries its load
    for (auto& c : cs) { wet += c.depth > 0; const double x = dot(c.rel, f); if (c.depth > 0 && c.kind == C_BELLY) lead = (std::max)(lead, x); x0 = (std::min)(x0, x); x1 = (std::max)(x1, x); }
    if (!wet) return w;
    const double k2 = (std::max)(150.0 * 150, 0.05 * (x1 - x0) * (x1 - x0));     // radius of gyration squared, cm2
    const V n = u.z < 0 ? u * -1 : u; V F{}, T{};
    for (auto& c : cs) {
        if (c.depth <= 0) continue;
        const V arm = c.rel - com, v = vel + cross(om, arm); const double sp = len(v); if (sp < 50) continue;   // resting on it: that is Archimedes' part
        const V way = v * (1 / sp); V q{};
        if (c.kind == C_WHEEL) q = way * -(0.9 * 2 * c.hw * (std::min)(c.depth, 60.0) * sp * sp);
        else {
            const double A = c.kind == C_BELLY ? 2 * wetHalf(c.hw, c.depth) * c.dl : c.dl * (std::min)(2 * c.depth, 300.0), vn = -dot(v, dot(c.n, c.n) > 0 ? c.n : n);
            if (vn > 0) q = (dot(c.n, c.n) > 0 ? c.n : n) * ((c.kind == C_BELLY ? 1.8 * exp((dot(c.rel, f) - lead) / 400) : 1.3) * A * sp * vn);
            q = q - way * (0.012 * A * sp * sp);                          // skin friction: what slows a flat skid
            if (c.nose) q = q - f * (0.35 * 2 * wetHalf(c.hw, c.depth) * (std::min)(c.depth, 200.0) * sp * (std::max)(0.0, dot(v, f)));
        }
        q = q * rhoHalf();
        const double most = 0.5 * sp * m / (1 + dot(arm, arm) / k2) / dt / wet, a = len(q); if (a > most) q = q * (most / a);   // never throws a part back the way it came
        F = F + q; T = T + cross(arm, q);
    }
    if (const double a = len(F) / m, lim = 8 * G; a > lim) { F = F * (lim / a); T = T * (lim / a); }
    w.dv = F * (dt / m); w.dw = T * (dt / (m * k2));
    if (const double a = len(w.dw), lim = 6 * dt; a > lim) w.dw = w.dw * (lim / a);
    return w;
}
// a hull that skims along the top is not dragged like one that ploughs: the share of waterForces' drag along the hull that is left
static double skimDrag(const V& vel, double sub) { const double sp = len(vel); return 1 - 0.75 * smooth01(sp / 1500 - 0.3) * (1 - smooth01(fabs(vel.z) / (std::max)(sp, 1.0) / 0.3)) * (1 - smooth01(sub / 0.6)); }
static WaterOut both(WaterOut a, const WaterOut& b, double dt) {            // the body's drag and the parts' together: 9 g at most
    a.dv = a.dv + b.dv; a.dw = a.dw + b.dw;
    if (const double g = len(a.dv), lim = 9 * G * dt; g > lim) a.dv = a.dv * (lim / g);
    return a;
}

// ---- what is seen and heard ----
// closing = the part's speed into the water, hs = along it (cm/s), hw = its half width. A flat fast touch throws a fan forward and to both
// sides, a steep one a crown and then the column that shoots up behind it; both grow with the speed, the mass and the part.
struct Jet { double t, x, y, k; };                                        // seconds from now, cm along the motion / to its right, spray size (sprayAt)
static double splashSize(double closing, double hs, double m, double hw) {
    const double x = clampd((closing + 0.12 * hs - 100) / 1300, 0, 1);
    return pow(x, 1.4) * clampd(cbrt(m / 3000), 0.6, 2.2) * clampd(hw / 45, 0.45, 1.5);
}
static double steepness(double closing, double hs) { return smooth01((closing / (std::max)(hypot(closing, hs), 1.0) - 0.15) / 0.5); }
static double splashJets(double closing, double hs, double m, double hw, std::vector<Jet>& out) {
    const double s = splashSize(closing, hs, m, hw), c = steepness(closing, hs); if (s < 0.03) return s;
    const int rows = 2 + (int)(3 * (std::min)(s, 1.0));
    if (c < 0.95) for (int i = 0; i < rows; i++) for (int k = -1; k <= 1; k += 2) { const double t = 0.06 * i; out.push_back({t, hw + 0.7 * hs * t, k * (hw + 30 + 0.35 * hs * t), s * (1 - 0.6 * c) * (1 - 0.6 * i / rows)}); }
    if (c > 0.15) {
        for (int i = 0; i < 6; i++) { const double a = i * 1.0472 + 0.5; out.push_back({0.02, 1.4 * hw * cos(a), 1.4 * hw * sin(a), 0.7 * s * c}); }
        if (s > 0.3) for (int i = 0; i < 5; i++) { const double a = i * 1.2566; out.push_back({0.16, 2.8 * hw * cos(a), 2.8 * hw * sin(a), 0.4 * s * c}); }
        out.push_back({0.24, 0, 0, 1.2 * s * c});
    }
    return s;
}
static void splashSound(uintptr_t ctx, const V& at, double s) {
    static uintptr_t fn = api->find_object("Function", "PlaySoundAtLocation", "GameplayStatics"), cdo = api->find_object("GameplayStatics", "Default__GameplayStatics", "/Script/Engine");
    static const std::wstring path = L"/Game/Sounds/Effect/Water/SC_Splash.SC_Splash";
    static const int oC = fn ? off(fn, "WorldContextObject") : -1, oS = fn ? off(fn, "Sound") : -1, oL = fn ? off(fn, "Location") : -1, oV = fn ? off(fn, "VolumeMultiplier") : -1, oP = fn ? off(fn, "PitchMultiplier") : -1;
    if (!cdo || oC < 0 || oS < 0 || oL < 0 || oV < 0 || oP < 0 || !softload::ready(ctx, {path})) return;
    const uintptr_t snd = softload::resident(path); if (!snd) return;
    for (int deep = 0; deep < (s > 0.8 ? 2 : 1); deep++) {                // a heavy one has a thump under it
        alignas(16) unsigned char p[0x100] = {0}; const double l[3] = {at.x, at.y, at.z}; const float vol = (float)clampd(0.25 + 0.9 * s, 0.25, 1.8), pitch = (float)(deep ? 0.45 : clampd(1.25 - 0.4 * s, 0.6, 1.25));
        memcpy(p + oC, &ctx, 8); memcpy(p + oS, &snd, 8); memcpy(p + oL, l, 24); memcpy(p + oV, &vol, 4); memcpy(p + oP, &pitch, 4);
        api->process_event(cdo, fn, p);
    }
}
// the three tracks an aircraft can draw: left, right (wheels or floats, else a wing tip) and the belly
struct Track { double hw = 0, k = 0; V at{}; int n = 0; };
static void tracksOf(const std::vector<Contact>& cs, double gs, const V& f, Track (&t)[3]) {
    for (auto& c : cs) {
        if (c.depth <= 0) continue;
        const bool wheel = c.kind == C_WHEEL; const int g = c.kind == C_BELLY || (wheel && fabs(c.lat) < 40) ? 1 : c.lat < 0 ? 0 : 2;
        const double hw = wheel ? 18 : c.kind == C_BELLY ? wetHalf(c.hw, c.depth) : clampd(0.4 * c.depth, 12, 0.5 * c.hw), k = clampd(0.12 + gs / 5000, 0, 0.9) * clampd(0.4 + c.depth / 60, 0.4, 1);
        Track& q = t[g];
        if (!q.n || hw > q.hw + 1 || (fabs(hw - q.hw) <= 1 && dot(c.rel, f) < dot(q.at, f))) { q.hw = hw; q.at = c.rel; }   // drawn from the widest part in the water
        q.k = (std::max)(q.k, k); q.n++;
    }
}
struct WetState { int idx = -1; bool seen = false, land = false; double was[20], nextLand = 0, next[4] = {0, 0, 0, 0}, size[4] = {0, 0, 0, 0}, nextRing = 0, nextSpray = 0, nextTrail = 0, nextWashRing = 0, nextBlade = 0, nextChop = 0; int run[3] = {0, 0, 0}; bool on[3] = {false, false, false}; V rel[20]; double at = 0; };
static std::unordered_map<uintptr_t, WetState> wetStates;
struct LateJet { double at, x, y, k; Ref v; };
static std::vector<LateJet> lateJets;
struct SeaApi {
    typedef void (*Trail)(uintptr_t, double, double, double, double, double); typedef void (*Ring)(double, double, double, double);
    typedef void (*TrackFn)(uintptr_t, double, double, double, double, double, double, double); typedef void (*Impact)(double, double, double, double, double);
    Trail trail = nullptr; Ring ring = nullptr; TrackFn track = nullptr; Impact impact = nullptr; double ask = 0;
    void find() {
        if (trail || now_s < ask) return;
        ask = now_s + 10;
        if (HMODULE m = GetModuleHandleW(L"mt_plugin_BoaterTown.dll")) { trail = (Trail)GetProcAddress(m, "BT_SeaWakeTrail"); ring = (Ring)GetProcAddress(m, "BT_SeaRing"); track = (TrackFn)GetProcAddress(m, "BT_SeaTrack"); impact = (Impact)GetProcAddress(m, "BT_SeaImpact"); }
        if (trail) MT_LOG("aircraft: wakes and rings on the sea are on%s", track ? "" : " (an older sea plugin: one plain wake per aircraft)");
    }
};
static SeaApi seaApi;
static void jetsTick() {
    for (size_t i = 0; i < lateJets.size();) {
        const LateJet j = lateJets[i]; if (j.at > now_s) { i++; continue; }
        lateJets.erase(lateJets.begin() + i); if (alive(j.v)) sprayAt(j.v.o, j.x, j.y, seaAt({j.x, j.y, vec(j.v.o, fLoc).z}), j.k);
    }
}
// every frame, for an aircraft near the camera and near the water
static void contactFx(Craft& h, const V& loc, const V& vel) {
    WetState& s = wetStates[h.v.o]; if (s.idx != h.v.idx) { s = WetState{}; s.idx = h.v.idx; }
    const V f = vec(h.v.o, fFwd), r = vec(h.v.o, fRight), u = vec(h.v.o, fUp); if (!finite3(f) || !finite3(r) || !finite3(u) || !finite3(vel)) return;
    static std::vector<Contact> cs; contactsOf(h, loc, f, r, u, cs);
    const double dt = now_s - s.at; const bool fresh = !s.seen || dt > 0.5 || dt <= 0; s.at = now_s; s.seen = true;
    const double gs = hypot(vel.x, vel.y); const V way = gs > 50 ? V{vel.x / gs, vel.y / gs, 0} : unit(V{f.x, f.y, 0});
    double lz; const bool lake = flight::lakeAt(loc, &lz);
    const double m = h.m0 > 0 ? h.m0 : h.kind == HELI ? 7000 : h.pf && h.pf->emptyKg > 0 ? h.pf->emptyKg : 2700;
    for (auto& c : cs) {
        const double was = fresh ? 1 : s.was[c.id]; const V dRel = fresh ? V{} : (c.rel - s.rel[c.id]) * (1 / dt);
        s.rel[c.id] = c.rel;
        if (c.depth < -8 || c.depth > 0 || fresh) s.was[c.id] = c.depth;      // 8 cm clear of it before the same part splashes again
        if (c.depth <= 0 || was > 0) continue;
        const double closing = -(vel.z + clampd(dRel.z, -3000, 3000)), w = c.kind == C_BELLY ? c.hw * 0.7 : c.hw;
        const double k = splashSize(closing, gs, m, w);
        // one splash per kind of part every 0.35 s, unless a harder one follows: the seven keel stations are one belly
        if (k < 0.03 || closing < 30 || (now_s < s.next[c.kind] && k < 1.4 * s.size[c.kind])) continue;
        s.next[c.kind] = now_s + 0.35; s.size[c.kind] = k;
        std::vector<Jet> js; splashJets(closing, gs, m, w, js); const V at = loc + c.rel;
        for (auto& j : js) if (lateJets.size() < 80) lateJets.push_back({now_s + j.t, at.x + way.x * j.x - way.y * j.y, at.y + way.y * j.x + way.x * j.y, j.k, h.v});
        splashSound(h.v.o, {at.x, at.y, at.z + c.depth}, k);
        if (!lake && now_s >= s.nextRing) {
            s.nextRing = now_s + 0.4;
            if (seaApi.ring) seaApi.ring(at.x, at.y, (std::max)(150 + 1250 * sqrt((std::min)(k, 1.0)), 200.0), 2.2 * w + 100);        // the white patch it leaves
            if (seaApi.impact && closing > 400 && k > 0.25) seaApi.impact(at.x, at.y, 5 * w, 3 * w, closing * steepness(closing, gs));   // and the wave ring of a steep one
        }
        static const char* kKind[] = {"belly", "wing tip", "tail", "wheel"};
        MT_LOG("aircraft %s: %s into the water, %.1f m/s down at %.0f km/h: splash %.2f, %s", objName(classOf(h.v.o)).c_str(), kKind[c.kind], closing / 100, gs * 0.036, k, steepness(closing, gs) > 0.5 ? "a crown" : "a fan");
    }
    // the way through it: spray off each wetted part, a track as wide as the part
    Track t[3]; tracksOf(cs, gs, f, t);
    const bool spray = now_s >= s.nextSpray && gs > 300; if (spray) s.nextSpray = now_s + 0.12;
    int widest = -1;
    for (int g = 0; g < 3; g++) {
        if (t[g].n && !s.on[g]) s.run[g]++;                                  // a new touch is a new track: nothing is drawn across the hop
        s.on[g] = t[g].n > 0; if (!t[g].n) continue;
        const V at = loc + t[g].at;
        if (spray) { const double k = clampd(gs / 6000, 0.05, 0.6) * clampd(t[g].hw / 60, 0.35, 1.3); const V p = at + way * (0.1 * gs) + V{-way.y, way.x, 0} * (((int)(now_s * 8) & 1 ? 1 : -1) * (t[g].hw + 20)); sprayAt(h.v.o, p.x, p.y, seaAt({p.x, p.y, loc.z}), k); }
        if (widest < 0 || t[g].hw > t[widest].hw) widest = g;
        if (!lake && seaApi.track && gs > 60) seaApi.track(h.v.o + g + 4 * (s.run[g] & 3), at.x, at.y, vel.x, vel.y, t[g].hw, t[g].k, 3.0);
    }
    if (widest >= 0 && !lake && !seaApi.track && seaApi.trail && gs > 80 && gs < 4000 && now_s >= s.nextTrail) { s.nextTrail = now_s + 0.7; const V at = loc + t[widest].at; seaApi.trail(h.v.o, at.x, at.y, vel.x, vel.y, t[widest].hw / 0.3); }
    // blades: water thrown along the blade's way, for as long as they turn in it
    if (now_s < s.nextBlade) return;
    s.nextBlade = now_s + 0.1;
    for (auto& p : h.parts) {
        if ((p.role != R_MAIN && p.role != R_PROP) || !alive(p.c) || !fCompLoc) continue;
        const double spin = p.role == R_MAIN ? h.spool : h.eng; const V ax = p.role == R_MAIN ? u : f, c = vec(p.c.o, fCompLoc); const double R = (std::max)(p.radius, 60.0);
        if (spin < 0.15 || lowTip(c, ax, R) > seaAt(c)) continue;
        const V down = unit(V{0, 0, -1} - ax * -ax.z), side = cross(ax, down); const double a = 0.5 * sin(now_s * 41); const V at = c + down * (R * cos(a)) + side * (R * sin(a) + 0.4 * R * spin);
        if (now_s >= s.nextChop) { s.nextChop = now_s + 0.5; splashSound(h.v.o, at, 0.5 * spin); }
        sprayAt(h.v.o, at.x, at.y, seaAt({at.x, at.y, loc.z}), clampd(R / 500, 0.3, 1.1) * spin);
    }
}
#ifdef HELI_SELFTEST
// flat and fast: it skips or slides; steep: it is stopped in a few metres. Writes the runs for the picture (dc_work/aircraft/water_png.py).
static int partTest() {
    FILE* out = nullptr; { char p[MAX_PATH]; GetModuleFileNameA(nullptr, p, MAX_PATH); fopen_s(&out, (std::string(p) + ".air_water.csv").c_str(), "w"); }
    struct { const char* sec; double m, vs, com, zc; Band b; } cr[] = {{"Cessna", 2735, 85, 80, 170, {86, 255}}, {"Airliner", 15535, 150, 430, 300, {140, 540}}, {"Heli", 7135, 1e9, 0, 200, {80, 370}}};
    struct { const char* n; double kmh, sink, pitch; } go[] = {{"flat", 105, 200, 5}, {"skid", 95, 100, 1}, {"steep", 170, 3300, -35}, {"drop", 5, 900, 0}};
    for (auto& c : cr) for (auto& g : go) {
        const HullShape* s = nullptr; for (auto& q : kHulls) if (!strcmp(q.sec, c.sec)) s = &q; if (!s) return 1;
        const double dt = 1 / 60.0, k = c.b.z1 > 500 ? 1.5 : 1; double p0 = g.pitch * D2R; V f{cos(p0), 0, sin(p0)}, u{-sin(p0), 0, cos(p0)}, om{}; const V r{0, 1, 0};
        V vel{g.kmh * k / 0.036, 0, -g.sink}, loc{0, 0, 0}; double low = 1e9; std::vector<Contact> cs; hullContacts(*s, f, r, u, cs); for (auto& q : cs) low = (std::min)(low, q.rel.z); loc.z = 100 - low;
        int hops = 0; bool wasWet = false; double amax = 0, stop = 0, stopX = 0, touch = -1, t1 = 0, deep = 0, wmax = 0, best = 0, bestC = 0;
        for (double t = 0; t < 25; t += dt) {
            cs.clear(); hullContacts(*s, f, r, u, cs); bool wet = false; double d = 0; for (auto& q : cs) { q.depth = -(loc.z + q.rel.z); wet |= q.depth > 0; d = (std::max)(d, q.depth); }
            if (wet && !wasWet) { hops++; std::vector<Jet> js; const double ss = splashJets(-vel.z, vel.x, c.m, 60, js); if (touch < 0) { touch = loc.x; t1 = t; } if (ss > best) best = ss, bestC = steepness(-vel.z, vel.x); if (out) for (auto& j : js) fprintf(out, "jet,%s,%s,%.3f,%.0f,%.0f,%.2f\n", c.sec, g.n, t + j.t, loc.x + j.x, j.y, j.k); }
            wasWet = wet; deep = (std::max)(deep, d);
            const double sub = subOf(c.b, loc, u, 0); WaterOut w = waterForces(floodVol(c.m, t - t1, 15), c.m, sub, vel, f, u, om, dt, skimDrag(vel, sub)); const WaterOut q = partForces(cs, vel, om, f, u, f * c.com + u * c.zc, c.m, dt);
            w = both(w, q, dt); amax = (std::max)(amax, len(w.dv) / dt / G);
            const double air = sub > 0.3 ? 0 : (std::min)(1.05, pow(hypot(vel.x, vel.z) * 0.036 / c.vs, 2) * (0.55 + 0.05 * atan2(f.z, f.x) / D2R)) * G;
            vel = vel + w.dv + V{0, 0, (air - G) * dt} - vel * (0.13 * air * dt / (std::max)(len(vel), 1.0));   // gliding, engine off
            om = om + w.dw - om * (std::min)(0.8 * dt, 1.0); f = unit(f + cross(om, f) * dt); u = unit(u - f * dot(u, f) + cross(om, u) * dt); loc = loc + vel * dt; wmax = (std::max)(wmax, len(om));
            if (!stop && touch >= 0 && hypot(vel.x, vel.z) < 500) stop = t - t1, stopX = loc.x - touch;
            if (out) fprintf(out, "run,%s,%s,%.3f,%.0f,%.0f,%.1f,%.1f,%.2f\n", c.sec, g.n, t, loc.x, loc.z + low, hypot(vel.x, vel.z) * 0.036, atan2(f.z, f.x) / D2R, len(w.dv) / dt / G);
            if (!finite3(vel) || !finite3(om)) return 2;
        }
        printf("%s, %s (%.0f km/h, %.1f m/s down): touches %d times, at most %.1f g, stopped after %.1f s and %.0f m, %.1f m under, turns %.1f rad/s, splash %.2f %s\n", c.sec, g.n, g.kmh * k, g.sink / 100, hops, amax, stop, stopX / 100, deep / 100, wmax, best, bestC > 0.5 ? "crown" : "fan");
        if (amax > 9.1 || wmax > 4) return 3;
        if (!strcmp(g.n, "flat") && c.vs < 1e8 && (hops < 2 || stopX < 5000 || bestC > 0.3)) return 4;
        if (!strcmp(g.n, "steep") && (stop <= 0 || stopX > 6000 || bestC < 0.6 || best < 0.8)) return 5;
    }
    if (out) fclose(out);
    // one wheel in the water: a narrow line on its own side, nothing from the dry belly; the pull is on that side
    std::vector<Contact> cs; hullContacts(kHulls[0], V{1, 0, 0}, V{0, 1, 0}, V{0, 0, 1}, cs); for (auto& c : cs) c.depth = -30;
    Track dry[3]; tracksOf(cs, 3000, V{1, 0, 0}, dry); for (auto& t : dry) if (t.n) return 6;
    Contact w; w.kind = C_WHEEL; w.id = 12; w.rel = V{0, 140, 0}; w.lat = 140; w.depth = 20; w.hw = 18; cs.push_back(w);
    Track one[3]; tracksOf(cs, 3000, V{1, 0, 0}, one); if (one[0].n || one[1].n || !one[2].n || one[2].hw != 18) return 7;
    const WaterOut p = partForces(cs, V{3500, 0, 0}, V{}, V{1, 0, 0}, V{0, 0, 1}, V{0, 0, 170}, 2735, 1 / 60.0); if (!(p.dv.x < 0 && p.dw.z > 0)) return 8;
    if (splashSize(100, 0, 2735, 50) > 0.02 || splashSize(1200, 0, 2735, 50) < 3 * splashSize(400, 0, 2735, 50) || splashSize(800, 0, 15000, 50) <= splashSize(800, 0, 2700, 50) || wetHalf(50, 5) > 25 || wetHalf(50, 80) != 50) return 9;
    return 0;
}
#endif
