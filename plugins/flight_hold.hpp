// flight_hold.hpp -- an aircraft in the air is never stopped by the game's map streaming (28 Dec 2026, air18); included by heli.hpp, namespace heli.
// Every vehicle, character and loose cargo asks one function each tick whether the map round it is loaded (exe+0x5c0da00 on 0.7.21: bool f(UWorld*, const FVector* at, float radius),
// true = a cell there is not in yet). On true the vehicle is made kinematic until it is: at 350 km/h that is a dead stop in the air, the speed gone, and the cargo, which asks for
// itself, is left standing or falling (28 Dec 11:06:51: the freighter, "Cargo Dropped!" twice, into the sea). For everything within 80 m of an aircraft that is flown here the answer is now "loaded".
struct Shield { volatile uintptr_t veh; volatile double x, y, z; volatile ULONGLONG at; };
static Shield shields[16]; static bool holdOff = false;
static bool flownNear(const double* p) {   // called from the game's ticks, any thread: no engine calls
    const ULONGLONG t = GetTickCount64();
    for (auto& s : shields) if (s.veh && t - s.at < 3000 && fabs(s.x - p[0]) < 8000 && fabs(s.y - p[1]) < 8000 && fabs(s.z - p[2]) < 8000) return true;   // 3 s: a long loading hitch
    return false;
}
static void shield(uintptr_t v, const V& at, bool on) {
    Shield* use = nullptr; const ULONGLONG t = GetTickCount64();
    for (auto& s : shields) if (s.veh == v) { use = &s; break; }
    if (!on) { if (use) use->veh = 0; return; }
    if (!use) for (auto& s : shields) if (!s.veh || t - s.at > 3000) { use = &s; break; }
    if (use) { use->x = at.x; use->y = at.y; use->z = at.z; use->at = t; use->veh = v; }
}
// Standing or taxiing it keeps the game's hold (a runway that is not there yet would let it fall through); ground = something solid was found below it.
static bool inFlight(bool ground, double agl, double speed, bool heliUp) { return ground ? agl > 150 || speed > 800 : speed > 800 || heliUp; }
static unsigned char* holdStub(uintptr_t site) {   // site: the function's first 15 bytes (mov rax, rsp; four saves through rax), replaced by a jump here
    unsigned char* s = (unsigned char*)VirtualAlloc(nullptr, 256, MEM_COMMIT | MEM_RESERVE, PAGE_EXECUTE_READWRITE);
    if (!s) return nullptr;
    unsigned char* q = s;
    auto put = [&](std::initializer_list<int> b) { for (int x : b) *q++ = (unsigned char)x; };
    auto put64 = [&](uint64_t v) { memcpy(q, &v, 8); q += 8; };
    put({0x51, 0x52, 0x48, 0x83, 0xEC, 0x38, 0xF3, 0x0F, 0x11, 0x54, 0x24, 0x20});      // push rcx, rdx; sub rsp, 38h; movss [rsp+20h], xmm2
    put({0x48, 0x89, 0xD1, 0x48, 0xB8}); put64((uint64_t)&flownNear); put({0xFF, 0xD0});   // mov rcx, rdx; call flownNear
    put({0xF3, 0x0F, 0x10, 0x54, 0x24, 0x20, 0x48, 0x83, 0xC4, 0x38, 0x5A, 0x59});       // movss xmm2, [rsp+20h]; add rsp, 38h; pop rdx, rcx
    put({0x84, 0xC0, 0x74, 0x03, 0x31, 0xC0, 0xC3});                                    // test al, al; je +3; xor eax, eax; ret
    memcpy(q, (void*)site, 15); q += 15;
    put({0xFF, 0x25, 0, 0, 0, 0}); put64(site + 15);
    FlushInstructionCache(GetCurrentProcess(), s, (SIZE_T)(q - s));
    return s;
}
static void hookHold() {
    auto f = find_sig("48 8B C4 48 89 58 08 48 89 68 10 48 89 70 18 48 89 78 20 41 56 48 81 EC B0 00 00 00 0F 29 70 E8 48 8B EA 0F 29 78 D8 0F 28 FA 44 0F 29 40 C8 48 8B F1");
    unsigned char* s = f.size() == 1 ? holdStub(f[0]) : nullptr;
    if (s) {
        unsigned char p[15] = {0x48, 0xB8}; uintptr_t to = (uintptr_t)s; memcpy(p + 2, &to, 8); p[10] = 0xFF; p[11] = 0xE0; p[12] = p[13] = p[14] = 0x90;
        holdOff = api->patch_bytes(f[0], p, sizeof p) != 0;
    }
    MT_LOG("aircraft: the game's stop for unloaded map is %s", holdOff ? "off for aircraft in flight" : "NOT found -- it may stop one in the air (its speed is given back afterwards)");
}
#ifdef HELI_SELFTEST
static int holdTest() {
    if (!inFlight(true, 300, 100, false) || !inFlight(true, 20, 5000, false) || inFlight(true, 20, 100, false) || inFlight(false, 1e6, 0, false) || !inFlight(false, 1e6, 9000, false) || !inFlight(false, 1e6, 0, true)) return 1;
    // the stub, run for real in front of a copy of the function's head: it returns what the rest makes of (rcx, rdx, xmm2), or 0 near an aircraft in flight
    const unsigned char game[] = {0x48, 0x8B, 0xC4, 0x48, 0x89, 0x58, 0x08, 0x48, 0x89, 0x68, 0x10, 0x48, 0x89, 0x70, 0x18,      // the 15 bytes
        0x48, 0x89, 0x78, 0x20, 0x48, 0x39, 0xE0, 0x75, 0x0E, 0xF3, 0x0F, 0x2C, 0xC2, 0x48, 0x01, 0xC8, 0x48, 0x03, 0x02, 0xC3, 0x90, 0x90, 0x90, 0x31, 0xC0, 0xC3};   // mov [rax+20h], rdi; cmp rax, rsp; jne bad; cvttss2si eax, xmm2; add rax, rcx; add rax, [rdx]; ret; bad: xor eax, eax; ret
    unsigned char* code = (unsigned char*)VirtualAlloc(nullptr, 256, MEM_COMMIT | MEM_RESERVE, PAGE_EXECUTE_READWRITE); memcpy(code, game, sizeof game);
    unsigned char* st = holdStub((uintptr_t)code); code[0] = 0x48; code[1] = 0xB8; memcpy(code + 2, &st, 8); code[10] = 0xFF; code[11] = 0xE0;
    auto fn = (long long (*)(long long, const double*, float))code; const double far_[3] = {1e6, 0, 0}, by[3] = {100, 5000, -300}; long long raw; memcpy(&raw, far_, 8);
    const long long a = fn(7, far_, 35.f); shield(1234, V{0, 0, 0}, true); const long long b = fn(7, by, 35.f), c = fn(7, far_, 35.f); shield(1234, V{}, false); memcpy(&raw, far_, 8);
    if (a != raw + 42 || c != a || b != 0) return 2;
    memcpy(&raw, by, 8); return fn(7, by, 35.f) == raw + 42 ? 0 : 3;
}
#endif
