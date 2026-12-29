// flight_data.hpp -- the flight framework's data files (27 Dec 2026): plugins\flight\*.ini, one file per mod, one section per aircraft type. Included by heli.hpp,
// namespace heli. Nothing here names an aircraft or a place. FLIGHT_FRAMEWORK.md is the reference for every key.
namespace flight {
struct Place { std::string name; double x, y; }; static std::vector<Place> places;
static std::string narrow(const std::wstring& w) { std::string s; for (wchar_t c : w) s += (char)c; return s; }
static std::vector<std::string> split(const std::string& s, char by) { std::vector<std::string> r; std::string c; for (char k : s + by) { if (k != by) { c += k; continue; } while (!c.empty() && c[0] == ' ') c.erase(0, 1); while (!c.empty() && c.back() == ' ') c.pop_back(); if (!c.empty()) r.push_back(c); c.clear(); } return r; }
static bool six(const std::wstring& w, double* b) { return swscanf(w.c_str(), L"%lf,%lf,%lf,%lf,%lf,%lf", b, b + 1, b + 2, b + 3, b + 4, b + 5) == 6; }
static bool needleOf(const std::string& s, Profile::Needle& n) {   // [~]Component value v:deg v:deg ...
    const auto w = split(s, ' '); if (w.size() < 4) return false;
    n.rel = w[0][0] == '~'; n.comp = w[0].substr(n.rel); n.val = w[1]; n.at.clear();
    for (size_t i = 2; i < w.size(); i++) { double a, b; if (sscanf(w[i].c_str(), "%lf:%lf", &a, &b) != 2 || (!n.at.empty() && a <= n.at.back().first)) return false; n.at.push_back({a, b}); }
    return true;
}
static double onDial(const std::vector<std::pair<double, double>>& t, double v) {
    if (v <= t[0].first) return t[0].second;
    for (size_t i = 1; i < t.size(); i++) if (v <= t[i].first) return t[i - 1].second + (t[i].second - t[i - 1].second) * (v - t[i - 1].first) / (t[i].first - t[i - 1].first);
    return t.back().second;
}
static bool widgetOf(const std::string& s, Profile::Widget& w) {   // Name text value format | Name turn value | Name horizon px-per-deg | Name map px-per-cm x0 y0 centreX centreY | Name show value
    const auto k = split(s, ' '); if (k.size() < 3) return false;
    w = {}; w.name = k[0]; w.kind = k[1]; size_t i = 2;
    if (w.kind == "text" || w.kind == "turn" || w.kind == "show") w.val = k[i++];
    if (w.kind == "text") { std::string f; for (; i < k.size(); i++) f += (f.empty() ? "" : " ") + k[i]; w.fmt.assign(f.begin(), f.end()); return !w.fmt.empty(); }
    for (; i < k.size(); i++) w.n.push_back(atof(k[i].c_str()));
    return w.kind == "turn" || w.kind == "show" || (w.kind == "horizon" && w.n.size() == 1) || (w.kind == "map" && w.n.size() == 5);
}
static void readFile(const std::wstring& path) {
    wchar_t names[8192] = {0}; GetPrivateProfileSectionNamesW(names, 8192, path.c_str());
    SRC = path; int made = 0;
    for (const wchar_t* s = names; *s; s += wcslen(s) + 1) {
        const std::string sec = narrow(s), type = lower(narrow(srcGet(s, L"Type")));
        auto numbered = [&](const wchar_t* key, auto use) { for (int i = 1; i <= 40; i++) { const std::string v = narrow(srcGet(s, (key + std::to_wstring(i)).c_str())); if (!v.empty() && !use(v)) MT_LOG("flight: %ls [%s] %ls%d is not understood: %s", path.c_str(), sec.c_str(), key, i, v.c_str()); } };
        if (sec == "Places") { numbered(L"", [](const std::string& v) { const auto p = split(v, ','); if (p.size() == 3) places.push_back({p[0], atof(p[1].c_str()), atof(p[2].c_str())}); return p.size() == 3; }); continue; }
        bool isGarage = false;
        for (auto& g : garages) if (_wcsicmp(g.sec, s) == 0) { isGarage = true; for (auto& e : {std::pair<const wchar_t*, double*>{L"X", &g.x}, {L"Y", &g.y}, {L"Z", &g.z}, {L"Yaw", &g.yaw}, {L"ExtX", &g.ex}, {L"ExtY", &g.ey}, {L"ExtZ", &g.ez}}) *e.second = srcNum(s, e.first, *e.second); }
        if (isGarage) { made++; continue; }
        if (type == "deck") {
            Deck d; for (auto& w : split(narrow(srcGet(s, L"Match")), '|')) d.match.push_back(lower(w));
            if (!d.match.empty() && six(srcGet(s, L"Box"), d.box)) deckSets.push_back(d), made++; else MT_LOG("flight: %ls [%s]: a deck needs Match= and Box=", path.c_str(), sec.c_str());
            continue;
        }
        if (type != "plane" && type != "helicopter") { if (!type.empty()) MT_LOG("flight: %ls [%s]: Type=%s is not known", path.c_str(), sec.c_str(), type.c_str()); continue; }
        Profile p; p.sec = sec; p.data = true; p.heli = type == "helicopter"; readProfile(p);
        if (p.match.empty()) { MT_LOG("flight: %ls [%s] has no Match= -- skipped", path.c_str(), sec.c_str()); continue; }
        if (p.heli) for (auto& v : heliVars) p.ht.push_back(srcNum(s, v.key.c_str(), *v.v));
        const std::string snd = lower(narrow(srcGet(s, L"Sound"))); p.sound = snd == "rotor" ? (int)snd::ROTOR : snd == "piston" ? (int)snd::PISTON : snd == "turboprop" ? (int)snd::TURBOPROP : -1;
        swscanf(srcGet(s, L"BandZ").c_str(), L"%lf,%lf", &p.band[0], &p.band[1]);
        p.wet0 = srcNum(s, L"HullWet", 0); p.hullDrag = clampd(srcNum(s, L"HullDrag", 1), 0, 1); p.rpmIdle = srcNum(s, L"RpmIdle", 700); p.rpmFull = srcNum(s, L"RpmFull", 0);
        six(srcGet(s, L"VehicleHold"), p.box);
        for (const wchar_t* k : {L"Parts", L"Parts2", L"Parts3"}) for (auto& e : split(narrow(srcGet(s, k)), ';')) { const size_t c = e.find(':'); if (c != std::string::npos) p.alias[e.substr(0, c)] = e.substr(c + 1); }
        numbered(L"Needle", [&](const std::string& v) { Profile::Needle n; if (!needleOf(v, n)) return false; p.needles.push_back(n); return true; });
        numbered(L"Widget", [&](const std::string& v) { Profile::Widget w; if (!widgetOf(v, w)) return false; p.widgets.push_back(w); widgetNames.push_back(w.name); return true; });
        p.screen = lower(narrow(srcGet(s, L"Screen"))); for (auto& w : split(p.screen, '|')) screenWords.push_back(w);
        planeHold[sec] = readHold(s); planeCabin[sec] = readCabin(s);
        profiles.push_back(p); made++;
    }
    SRC.clear(); MT_LOG("flight: %ls: %d entries", path.c_str(), made);
}
static void readAll(const std::wstring& dir) {
    WIN32_FIND_DATAW fd; HANDLE h = FindFirstFileW((dir + L"\\*.ini").c_str(), &fd); std::vector<std::wstring> f;
    if (h != INVALID_HANDLE_VALUE) { do f.push_back(dir + L"\\" + fd.cFileName); while (FindNextFileW(h, &fd)); FindClose(h); }
    std::sort(f.begin(), f.end()); for (auto& p : f) readFile(p);
}

// the disc instead of the blades once they turn fast
static void blur(Craft& h) {
    static uintptr_t fHide = api->find_object("Function", "SetHiddenInGame", "SceneComponent"); static const int pH = fHide ? off(fHide, "NewHidden") : -1;
    bool any = false; for (auto& p : h.parts) any |= p.role == R_BLUR;
    if (!any || pH < 0) return;
    const bool fast = (h.kind == HELI ? h.spool : h.eng) > 0.5;
    for (auto& p : h.parts) {
        if (p.role != R_BLUR && p.role != R_MAIN && p.role != R_PROP) continue;
        const int show = p.role == R_BLUR ? fast : !fast;
        if (p.shown == show || !alive(p.c)) continue;
        p.shown = show; unsigned char q[8] = {0}; q[pH] = !show; api->process_event(p.c.o, fHide, q);
    }
}
static const Place* nearest(double* km, double* bearing) {
    const Place* b = nullptr; double best = 1e18;
    for (auto& p : places) { const double d = hypot(p.x - hud.px, p.y - hud.py); if (d < best) best = d, b = &p; }
    if (b) { *km = best / 1e5; *bearing = atan2(b->y - hud.py, b->x - hud.px) / D2R + 90; }   // 0 = north = -Y
    return b;
}
static double valueOf(const std::string& n, const Craft& h) {
    double km = 0, br = 0;
    struct { const char* n; double v; } t[] = {{"ias", hud.ias}, {"kt", hud.ias / 1.852}, {"gs", hud.gs}, {"rpm", hud.rpm}, {"alt", hud.altSea}, {"altft", hud.altSea * 3.2808}, {"agl", hud.agl}, {"vs", hud.vs}, {"fpm", hud.vs * 196.85},
        {"bank", hud.bank}, {"pitch", hud.pitch}, {"hdg", hud.hdg}, {"fuel", hud.fuel * 100}, {"eng", h.kind == HELI ? h.spool : h.eng}, {"lever", (h.kind == HELI ? h.coll : h.thr) * 100}, {"flaps", hud.flap * 100}, {"slip", hud.slip}, {"g", hud.gload},
        {"ail", h.defl[0]}, {"elev", h.defl[1]}, {"rud", h.defl[2]}};
    for (auto& e : t) if (n == e.n) return e.v;
    if (n == "altft1000") return fmod((std::max)(hud.altSea * 3.2808, 0.0), 1000.0);     // the long and the short hand of an altimeter
    if (n == "altft10000") return fmod((std::max)(hud.altSea * 3.2808, 0.0), 10000.0);
    if (n == "alt1000") return fmod((std::max)(hud.altSea, 0.0), 1000.0);
    if (n == "pullup") return !hud.landed && !hud.floating && hud.vs < -8 && hud.agl < -hud.vs * 7;
    if (n == "stall") return hud.stall;
    if (n == "placekm") return nearest(&km, &br) ? km : 0;
    if (n == "placedir") return nearest(&km, &br) ? br - hud.hdg : 0;
    return 0;
}
static void setText(uintptr_t o, const std::wstring& s) {
    static uintptr_t fT = api->find_object("Function", "SetText", "TextBlock"), fC = api->find_object("Function", "Conv_StringToText", "KismetTextLibrary"), cdo = api->find_object("KismetTextLibrary", "Default__KismetTextLibrary", "/Script/Engine");
    static const int pIn = fC ? off(fC, "InString") : -1, pR = fC ? off(fC, "ReturnValue") : -1, pT = fT ? off(fT, "InText") : -1;
    static std::unordered_map<std::wstring, std::array<unsigned char, 24>> made;           // each text is built once and kept: the readings repeat
    if (pIn < 0 || pR < 0 || pT < 0 || !cdo) return;
    auto it = made.find(s);
    if (it == made.end()) {
        alignas(16) unsigned char q[0x80] = {0}; struct { const wchar_t* d; int n, m; } fs{s.c_str(), (int)s.size() + 1, (int)s.size() + 1};
        memcpy(q + pIn, &fs, 16); api->process_event(cdo, fC, q); std::array<unsigned char, 24> t; memcpy(t.data(), q + pR, 24); it = made.emplace(s, t).first;
    }
    alignas(16) unsigned char q[0x40] = {0}; memcpy(q + pT, it->second.data(), 24); api->process_event(o, fT, q);
}
// the pilot's own instruments: needles (components) and screens (the dashboard widget's elements)
static void panel(Craft& h) {
    const Profile* P = h.pf ? h.pf : h.hp;
    if (!P->data) return;
    for (auto& p : h.parts) {
        if (p.role != R_NEEDLE || p.needle >= (int)P->needles.size() || !alive(p.c)) continue;
        const Profile::Needle& n = P->needles[p.needle]; const Q4 rest = quatOf(p.baseRot[0], p.baseRot[1], p.baseRot[2]);
        double to = onDial(n.at, valueOf(n.val, h));                                      // clock degrees: 0 = up, clockwise for the pilot, who looks along +X
        if (!n.rel) { const V x = axisX(rest); to -= atan2(x.y, x.z) / D2R; }           // a needle points along its own +X
        double r[3]; rotOf(mul({sin(-to * D2R / 2), 0, 0, cos(to * D2R / 2)}, rest), r); relRot(p.c, r[0], r[1], r[2]);
    }
    if (P->widgets.empty()) return;
    static uintptr_t fA = api->find_object("Function", "SetRenderTransformAngle", "Widget"), fM = api->find_object("Function", "SetRenderTranslation", "Widget"), fV = api->find_object("Function", "SetVisibility", "Widget");
    static const int pA = fA ? off(fA, "Angle") : -1, pM = fM ? off(fM, "Translation") : -1, pV = fV ? off(fV, "InVisibility") : -1;
    static std::unordered_map<uintptr_t, std::wstring> said; static double nextText = 0, nextList = 0; static std::vector<Ref> list;
    if (now_s >= nextList) { nextList = now_s + 1; std::lock_guard<std::mutex> g(lock); list = screens; if (said.size() > 500) said.clear(); }
    const bool texts = now_s >= nextText; if (texts) nextText = now_s + 0.2;
    auto angle = [&](uintptr_t o, double a) { if (pA < 0) return; unsigned char q[0x10] = {0}; const float f = (float)a; memcpy(q + pA, &f, 4); api->process_event(o, fA, q); };
    auto move = [&](uintptr_t o, double x, double y) { if (pM < 0) return; alignas(16) unsigned char q[0x20] = {0}; const double v[2] = {x, y}; memcpy(q + pM, v, 16); api->process_event(o, fM, q); };
    for (auto& r : list) {
        if (!alive(r)) continue;
        const std::string name = objName(r.o);
        for (auto& w : P->widgets) if (w.name == name) {
            if (w.kind == "horizon") { const double a = -hud.bank * D2R, d = hud.pitch * w.n[0]; angle(r.o, -hud.bank); move(r.o, -sin(a) * d, cos(a) * d); }
            else if (w.kind == "map") move(r.o, w.n[3] - (hud.px - w.n[1]) * w.n[0], w.n[4] - (hud.py - w.n[2]) * w.n[0]);
            else if (w.kind == "turn") angle(r.o, valueOf(w.val, h));
            else if (texts) {
                wchar_t b[96] = {0}; double km, br;
                if (w.kind == "show") wcscpy(b, valueOf(w.val, h) > 0 ? L"1" : L"0");
                else if (w.val == "placename") { const Place* p = nearest(&km, &br); if (p) swprintf(b, 96, L"%hs", p->name.c_str()); }
                else if (w.fmt.find(L"%.") != std::wstring::npos && w.fmt.find(L'%') == w.fmt.rfind(L'%')) swprintf(b, 96, w.fmt.c_str(), valueOf(w.val, h) + 0.0);
                if (said[r.o] == b) continue;
                said[r.o] = b;
                if (w.kind == "text") setText(r.o, b);
                else if (pV >= 0) { unsigned char q[8] = {0}; q[pV] = b[0] == L'1' ? 3 : 1; api->process_event(r.o, fV, q); }   // HitTestInvisible / Collapsed
            }
        }
    }
}

// Vehicles that stand in a hold (VehicleHold=, ramp shut or in the air) or on a moving deck ([..] Type=deck) are fixed to it until somebody drives them,
// or the aircraft is down with its ramp open. Single player / host only: this machine must own both.
struct Held { Ref child, on; bool deck; V vel; };
static std::vector<Held> held_;
static uintptr_t rootOf(uintptr_t v) { uintptr_t r = 0; api->process_event(v, fRoot, &r); return aliveObj(r) && api->is_a(classOf(r), cPrim) ? r : 0; }
static bool simulating(uintptr_t root) { unsigned char q[0x20] = {0}; api->process_event(root, fIsSim, q); return q[oSimRet] != 0; }
static bool driven(uintptr_t v) { const uintptr_t c = oPawnCtrl >= 0 ? get<uintptr_t>(v + oPawnCtrl) : 0; return c && aliveObj(c); }
static bool inBox(const double* b, const V& p) { return p.x > b[0] && p.x < b[1] && p.y > b[2] && p.y < b[3] && p.z > b[4] && p.z < b[5]; }
static void fix(const Ref& c, const Ref& on, bool deck, bool take, V vel) {
    static uintptr_t fSim = api->find_object("Function", "SetSimulatePhysics", "PrimitiveComponent"), fAt = api->find_object("Function", "K2_AttachToActor", "Actor"), fDe = api->find_object("Function", "K2_DetachFromActor", "Actor"), fCo = api->find_object("Function", "SetActorEnableCollision", "Actor");
    static const int pS = fSim ? off(fSim, "bSimulate") : -1, pP = fAt ? off(fAt, "ParentActor") : -1, aL = fAt ? off(fAt, "LocationRule") : -1, aR = fAt ? off(fAt, "RotationRule") : -1, aS = fAt ? off(fAt, "ScaleRule") : -1, dL = fDe ? off(fDe, "LocationRule") : -1, dR = fDe ? off(fDe, "RotationRule") : -1, dS = fDe ? off(fDe, "ScaleRule") : -1;
    if (pS < 0 || pP < 0 || aL < 0 || aR < 0 || aS < 0 || dL < 0 || dR < 0 || dS < 0 || !fCo || !alive(c)) return;
    const uintptr_t root = rootOf(c.o); if (!root) return;
    unsigned char s[8] = {0}, k[8] = {0}; alignas(16) unsigned char a[0x40] = {0}; s[pS] = !take; k[0] = !take;
    if (!deck) api->process_event(c.o, fCo, k);                                           // in a hold it must not push the walls that carry it
    if (take) { api->process_event(root, fSim, s); memcpy(a + pP, &on.o, 8); a[aL] = a[aR] = a[aS] = 1; api->process_event(c.o, fAt, a); }
    else {
        a[dL] = a[dR] = a[dS] = 1; api->process_event(c.o, fDe, a); api->process_event(root, fSim, s);
        if (fSetLinVel) { static const int pV = off(fSetLinVel, "NewVel"); alignas(16) unsigned char q[0x40] = {0}; if (pV >= 0) { memcpy(q + pV, &vel, 24); api->process_event(root, fSetLinVel, q); } }
    }
    MT_LOG("%s %s %s %s", objName(classOf(c.o)).c_str(), take ? "is fixed" : "is free again", deck ? "on the deck of" : "in the hold of", alive(on) ? objName(classOf(on.o)).c_str() : "(gone)");
}
static bool shut(Craft& h) { const Doors& d = doorsOf(h); for (auto& a : holdsOf(h)) if (uintptr_t m = mainDoor(d, a)) return get<uint8_t>(m + oDoorState) == 0; return true; }
static void carryTick() {
    static std::unordered_map<uintptr_t, V> deckAt; static std::unordered_map<uintptr_t, std::pair<V, double>> still; static std::unordered_map<uintptr_t, double> since; static double next = 0, last = 0;
    if (!wanted) return;
    const double dt = last > 0 ? now_s - last : 0; last = now_s;
    std::vector<Ref> vs, ds; { std::lock_guard<std::mutex> g(lock); ds = decks; if (now_s >= next) vs = vehicles; }
    std::unordered_map<uintptr_t, V> dv;
    for (auto& d : ds) if (alive(d)) { const V p = vec(d.o, fLoc); if (deckAt.count(d.o) && dt > 1e-3) dv[d.o] = (p - deckAt[d.o]) * (1 / dt); deckAt[d.o] = p; }
    for (size_t i = held_.size(); i-- > 0;) {
        Held& e = held_[i];
        if (!alive(e.child)) { held_.erase(held_.begin() + i); continue; }
        bool go = !alive(e.on) || driven(e.child.o);
        if (!go) { if (e.deck) e.vel = dv[e.on.o]; else { auto c = crafts.find(e.on.o); e.vel = vec(e.on.o, fVel); go = c == crafts.end() || (!shut(c->second) && c->second.agl < 150); } }
        if (go) { fix(e.child, e.on, e.deck, false, e.vel); since.erase(e.child.o); held_.erase(held_.begin() + i); }
    }
    if (now_s < next) return;
    next = now_s + 0.25;
    for (auto& v : vs) {
        if (!alive(v) || driven(v.o) || !simulatesHere(v.o)) continue;
        { bool auth = false; if (fHasAuth) api->process_event(v.o, fHasAuth, &auth); if (!auth) continue; }
        bool have = false; for (auto& e : held_) have |= e.child.o == v.o; if (have) continue;
        const V at = vec(v.o, fLoc); Ref on; bool deck = false;
        for (auto& c : crafts) if (c.first != v.o && alive(c.second.v)) { Craft& h = c.second; const Profile* P = h.pf ? h.pf : h.hp; if (P->box[1] > P->box[0] && len(at - vec(c.first, fLoc)) < 3000 && inBox(P->box, bodyOf(c.first, at)) && (shut(h) || h.agl > 150)) on = h.v; }
        if (!on.o) for (auto& d : ds) if (alive(d)) { const std::string n = lower(objName(classOf(d.o))); for (auto& s : deckSets) if (has(n, s.match) && inBox(s.box, bodyOf(d.o, at))) on = d, deck = true; }
        if (!on.o) { since.erase(v.o); continue; }
        const V rel = bodyOf(on.o, at); auto& st = still[v.o];
        if (!since.count(v.o) || len(rel - st.first) > 8) { since[v.o] = now_s; st.first = rel; continue; }   // it must have stood still for a second first
        const uintptr_t root = rootOf(v.o);
        if (now_s - since[v.o] < 1 || !root || !simulating(root)) continue;
        held_.push_back({v, on, deck, V{}}); fix(v, on, deck, true, V{});
    }
}
}  // namespace flight
