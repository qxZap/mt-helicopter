// flight_rest.hpp -- the first half of the flight framework's data side (27 Dec 2026): what the scan thread and the moving parts need. Included by heli.hpp,
// namespace heli; the file reader, needles, screens and carrying are in flight_data.hpp. The ini format is written down in FLIGHT_FRAMEWORK.md.
struct HVar { std::wstring key; double* v; };
static std::vector<HVar> heliVars;                    // the helicopter tuning is one set of globals: each type's own values are put in before its turn
static void useHeli(const Craft& h) {
    static const Profile* now = &heliP;
    if (h.kind != HELI || h.hp == now || h.hp->ht.size() != heliVars.size()) return;
    now = h.hp; for (size_t i = 0; i < heliVars.size(); i++) *heliVars[i].v = now->ht[i];
}
// a part that was modelled with a rotation of its own turns in its own frame, on top of it (UE's FRotator <-> FQuat)
struct Q4 { double x = 0, y = 0, z = 0, w = 1; };
static Q4 quatOf(double p, double y, double r) {
    p *= D2R / 2; y *= D2R / 2; r *= D2R / 2; const double sp = sin(p), cp = cos(p), sy = sin(y), cy = cos(y), sr = sin(r), cr = cos(r);
    return {cr * sp * sy - sr * cp * cy, -cr * sp * cy - sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy};
}
static Q4 mul(const Q4& a, const Q4& b) {              // b first, then a
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}
static void rotOf(const Q4& q, double out[3]) {
    const double s = q.z * q.x - q.w * q.y, yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) / D2R;
    if (fabs(s) > 0.4999995) { out[0] = s < 0 ? -90 : 90; out[1] = yaw; out[2] = (s < 0 ? -yaw : yaw) - 2 * atan2(q.x, q.w) / D2R; return; }
    out[0] = asin(2 * s) / D2R; out[1] = yaw; out[2] = atan2(-2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)) / D2R;
}
static V axisX(const Q4& q) { return {1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y + q.w * q.z), 2 * (q.x * q.z - q.w * q.y)}; }
static void turn(const Part& p, double pitch, double yaw, double roll) {
    if (!p.rest) { relRot(p.c, pitch, yaw, roll); return; }
    double r[3]; rotOf(mul(quatOf(p.baseRot[0], p.baseRot[1], p.baseRot[2]), quatOf(pitch, yaw, roll)), r); relRot(p.c, r[0], r[1], r[2]);
}

static int roleOf(const std::string& n, char& side);
namespace flight {
static std::vector<Ref> vehicles, lakes, decks, screens;          // filled by the scan thread, under lock
struct Deck { std::vector<std::string> match; double box[6]; }; static std::vector<Deck> deckSets;
static std::vector<std::string> widgetNames, screenWords;
static bool wanted = false;                                       // some file asks for more than the aircraft themselves
static uintptr_t cBody, cOcean, cRiver, cActor, cText, cCanvas;
static bool has(const std::string& s, const std::vector<std::string>& w) { for (auto& x : w) if (s.find(x) != std::string::npos) return true; return false; }
static void classes() {
    if (cActor) return;
    cBody = api->find_object("Class", "WaterBody", "/Script/Water"); cOcean = api->find_object("Class", "WaterBodyOcean", "/Script/Water"); cRiver = api->find_object("Class", "WaterBodyRiver", "/Script/Water");
    cText = api->find_object("Class", "TextBlock", "/Script/UMG"); cCanvas = api->find_object("Class", "CanvasPanel", "/Script/UMG"); cActor = api->find_object("Class", "Actor", "/Script/Engine");
}
static bool sorted(int i, uintptr_t o, uintptr_t cls, std::vector<Ref>& lake, std::vector<Ref>& deck, std::vector<Ref>& wid) {
    static std::unordered_map<uintptr_t, char> kinds;             // what a class is, asked once: this runs over every object
    if (kinds.size() > 20000) kinds.clear();
    auto k = kinds.find(cls);
    if (k == kinds.end()) {
        char v = 0;
        if (cBody && api->is_a(cls, cBody)) v = (cOcean && api->is_a(cls, cOcean)) || (cRiver && api->is_a(cls, cRiver)) ? 0 : 1;
        else if (!deckSets.empty() && cActor && api->is_a(cls, cActor)) { const std::string n = lower(objName(cls)); for (auto& d : deckSets) if (has(n, d.match)) v = 2; }
        else if (!widgetNames.empty() && (cls == cText || cls == cCanvas)) v = 3;
        k = kinds.emplace(cls, v).first;
    }
    if (k->second == 1) lake.push_back({i, o});
    else if (k->second == 2) deck.push_back({i, o});
    else if (k->second == 3) {
        const uintptr_t tree = outerOf(o), w = tree ? outerOf(tree) : 0;
        if (w && has(lower(objName(classOf(w))), screenWords)) { const std::string n = objName(o); for (auto& x : widgetNames) if (x == n) { wid.push_back({i, o}); break; } }
    }
    return k->second != 0;
}
static int role(const Profile* q, const std::string& n, Part& p) {
    if (q && q->data) {
        for (size_t k = 0; k < q->needles.size(); k++) if (q->needles[k].comp == n) { p.needle = (int)k; return R_NEEDLE; }
        auto a = q->alias.find(n); if (a != q->alias.end()) return roleOf(a->second, p.side);
    }
    return roleOf(n, p.side);
}
// the rotation it was built with: read the first time it is seen, before anything of ours turned it (scan thread only)
static void restOf(Part& p) {
    static std::unordered_map<uintptr_t, std::pair<int, std::array<double, 3>>> seen;
    static const int oR = [] { uintptr_t c = api->find_object("Class", "SceneComponent", "/Script/Engine"); return c ? off(c, "RelativeRotation") : -1; }();
    if (oR < 0) return;
    auto& s = seen[p.c.o];
    if (s.first != p.c.idx + 1) { s.first = p.c.idx + 1; memcpy(s.second.data(), (void*)(p.c.o + oR), 24); }
    memcpy(p.baseRot, s.second.data(), 24); p.rest = p.needle >= 0 || fabs(p.baseRot[0]) + fabs(p.baseRot[1]) + fabs(p.baseRot[2]) > 1e-3;
}
// a lake's surface over a point. shortcut: inside the lake's box in plan and within 40 m of its level; dry ground lower than the lake beside it would count as water
static bool lakeAt(const V& p, double* z) {
    static uintptr_t fB = api ? api->find_object("Function", "GetActorBounds", "Actor") : 0; static const int oO = fB ? off(fB, "Origin") : -1, oE = fB ? off(fB, "BoxExtent") : -1;
    struct L4 { double x0, y0, x1, y1, z; int idx; }; static std::unordered_map<uintptr_t, L4> known; static std::vector<Ref> list; static double next = 0;
    if (!fB || oO < 0 || oE < 0) return false;
    if (now_s >= next) { next = now_s + 1; std::lock_guard<std::mutex> g(lock); list = lakes; }
    for (auto& r : list) {
        if (!alive(r)) continue;
        L4& k = known[r.o];
        if (k.idx != r.idx + 1) {
            alignas(16) unsigned char q[0x80] = {0}; api->process_event(r.o, fB, q); V o, e; memcpy(&o, q + oO, 24); memcpy(&e, q + oE, 24);
            k = {o.x - e.x, o.y - e.y, o.x + e.x, o.y + e.y, vec(r.o, fLoc).z, r.idx + 1};
            MT_LOG("water: %s, level %.0f, %.0f x %.0f m", objName(r.o).c_str(), k.z, e.x / 50, e.y / 50);
        }
        if (fabs(k.z - kSeaZ) > 200 && p.x > k.x0 && p.x < k.x1 && p.y > k.y0 && p.y < k.y1 && fabs(p.z - k.z) < 4000) { *z = k.z; return true; }
    }
    return false;
}
}  // namespace flight
