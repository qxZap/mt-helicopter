// heli_garage.hpp -- a repair garage only planes and one only helicopters are sent to (27 Dec 2026; included by heli.hpp, namespace heli).
// Two of the game's own garages (GarageActorBP), spawned at the places in aircraft.ini [PlaneGarage] / [HeliGarage] on every machine,
// the way boater_town.cpp places its boat garages; the hangar and the marked pad round them are in the level.
// Who may use which garage is garage_rule.hpp's: it goes by the tag these garages and the aircraft rows' GarageGameplayTagQuery carry.
struct Garage { const wchar_t* sec; int kind; const wchar_t* tag; double x, y, z, yaw, ex, ey, ez; uintptr_t actor; int idx; };
static Garage garages[2] = {   // Mangalia Airport: hangar.py and helipad 4 (airport.py bays())
    {L"PlaneGarage", PLANE, L"Vehicle.Aircraft.Plane", -1872308.6, -1597860.2, -21859.5, -45, 1700, 1900, 500, 0, -1},
    {L"HeliGarage", HELI, L"Vehicle.Aircraft.Heli", -1837642.7, -1563229.6, -21859.5, -45, 1300, 1300, 400, 0, -1}};
static bool towOn = false;          // garagerule::install()'s answer; without the rule none is placed (a car could be sent into them)
static uintptr_t gBegin, gFinish, gStatics, gToName, gStrCDO, gAddTag, gTagCDO, gBoxExt, gColl, gComps, gScale, gBox;
static void tagActor(uintptr_t a, int oTags, const wchar_t* tag) {   // boater_town.cpp's tagGarage: the container goes through the call by reference
    unsigned char pn[0x20] = {0}; alignas(8) unsigned char pa[0x40] = {0};
    struct { const wchar_t* d; int n, m; } fs{tag, (int)wcslen(tag) + 1, (int)wcslen(tag) + 1};
    memcpy(pn + off(gToName, "InString"), &fs, sizeof fs); api->process_event(gStrCDO, gToName, pn);
    const int c = off(gAddTag, "TagContainer");
    memcpy(pa + c, (void*)(a + oTags), 32); memcpy(pa + off(gAddTag, "Tag"), pn + off(gToName, "ReturnValue"), 8);
    api->process_event(gTagCDO, gAddTag, pa); wr(a + oTags, pa + c, 32);
}
static void placeGarages() {   // game thread, a few times a minute: once per world, when the class is in memory
    static uintptr_t lastWorld = 0; static double next = 0;
    if (!towOn || now_s < next) return;
    next = now_s + 2;
    const uintptr_t pc = playerPC(), pawn = playerPawn(), lvl = pc ? outerOf(pc) : 0, world = lvl ? outerOf(lvl) : 0;
    if (!pawn || !world || world == lastWorld) return;
    static const std::wstring path = L"/Game/Objects/GarageActorBP.GarageActorBP_C";
    if (!softload::ready(pawn, {path})) return;
    lastWorld = world;
    const uintptr_t cls = softload::resident(path), cG = api->find_object("Class", "MTGarageActor", "/Script/MotorTown");
    auto fn = [](const char* n, const char* o) { return api->find_object("Function", n, o); };
    gBegin = fn("BeginDeferredActorSpawnFromClass", "GameplayStatics"); gFinish = fn("FinishSpawningActor", "GameplayStatics"); gStatics = api->find_object("GameplayStatics", "Default__GameplayStatics", "/Script/Engine");
    gToName = fn("Conv_StringToName", "KismetStringLibrary"); gStrCDO = api->find_object("KismetStringLibrary", "Default__KismetStringLibrary", "/Script/Engine");
    gAddTag = fn("AddGameplayTag", "BlueprintGameplayTagLibrary"); gTagCDO = api->find_object("BlueprintGameplayTagLibrary", "Default__BlueprintGameplayTagLibrary", "/Script/GameplayTags");
    gBoxExt = fn("SetBoxExtent", "BoxComponent"); gColl = fn("SetCollisionEnabled", "PrimitiveComponent"); gComps = fn("K2_GetComponentsByClass", "Actor"); gScale = fn("SetWorldScale3D", "SceneComponent"); gBox = api->find_object("Class", "BoxComponent", "/Script/Engine");
    const int oF = cG ? off(cG, "GarageFlags") : -1, oT = cG ? off(cG, "GameplayTags") : -1, oB = cG ? off(cG, "SizeBoxComponent") : -1;
    if (!cls || oF < 0 || oT < 0 || oB < 0 || !gBegin || !gFinish || !gStatics || !gToName || !gStrCDO || !gAddTag || !gTagCDO || !gBoxExt || !gColl || !gComps || !gScale || !gBox) { MT_LOG("aircraft garages: a class or function was not found -- none placed"); return; }
    for (auto& g : garages) {
        g.actor = 0; g.idx = -1;
        if (g.x == 0 && g.y == 0) continue;
        alignas(16) unsigned char t[96], p[0xA0] = {0}, q[0x80] = {0};
        const double h = g.yaw * D2R / 2, rot[4] = {0, 0, sin(h), cos(h)}, at[4] = {g.x, g.y, g.z, 0}, one[4] = {1, 1, 1, 0};
        memcpy(t, rot, 32); memcpy(t + 32, at, 32); memcpy(t + 64, one, 32);
        memcpy(p, &pawn, 8); memcpy(p + 8, &cls, 8); memcpy(p + 16, t, 96); p[112] = 1;   // AlwaysSpawn
        api->process_event(gStatics, gBegin, p);
        uintptr_t a = 0; memcpy(&a, p + 136, 8);
        if (!a) { MT_LOG("aircraft garage %ls: spawn failed", g.sec); continue; }
        const int flags = 3; wr(a + oF, &flags, 4);   // large vehicles too, wheel specialist too
        tagActor(a, oT, g.tag);
        memcpy(q, &a, 8); memcpy(q + 16, t, 96); api->process_event(gStatics, gFinish, q);
        struct { double x, y, z; bool upd; } e = {g.ex, g.ey, g.ez, true};
        if (uintptr_t b = get<uintptr_t>(a + oB)) api->process_event(b, gBoxExt, &e);
        struct { uintptr_t cls, data; int num, max; } cq = {cPrim, 0, 0, 0}; api->process_event(a, gComps, &cq);
        for (int i = 0; cq.data && i < cq.num && i < 128; i++) {   // the zone the player repairs in: a trigger, never a wall
            const uintptr_t c = get<uintptr_t>(cq.data + 8ull * i);
            if (!c || objName(c).find("InteractionCube") == std::string::npos) continue;
            if (api->is_a(classOf(c), gBox)) api->process_event(c, gBoxExt, &e);
            else { double s[3] = {g.ex / 50, g.ey / 50, g.ez / 50}; api->process_event(c, gScale, s); }
            unsigned char k[8] = {0}; k[off(gColl, "NewType")] = 1; api->process_event(c, gColl, k);
        }
        g.actor = a; g.idx = get<int>(a + L().obj_index, -1);
        MT_LOG("aircraft garage %ls at %.0f %.0f %.0f yaw %.0f, %.0f x %.0f x %.0f m, tag %ls", g.sec, g.x, g.y, g.z, g.yaw, g.ex / 50, g.ey / 50, g.ez / 50, g.tag);
    }
}
