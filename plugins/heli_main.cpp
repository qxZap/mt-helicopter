// Aircraft lab plugin (24 Dec 2026): heli.hpp alone, as plugins\mt_plugin_AircraftLab.dll -- not part of any release.
// Built by build_heli.bat into out_heli\. With /DHELI_SELFTEST it is an exe that checks heli.hpp's math and exits.
#include "heli.hpp"
#ifdef HELI_SELFTEST
int main(int n, char** a) {   // [flight.csv] [folder for the sound samples] [folder of flight data files]
    int r = heli::selfTest(n > 1 && *a[1] ? a[1] : nullptr, n > 2 && *a[2] ? a[2] : nullptr, n > 3 ? a[3] : nullptr); printf(r ? "heli selftest FAILED: case %d\n" : "heli selftest ok\n", r); return r; }
#else
extern "C" __declspec(dllexport) int PluginInit(const MtApi* a) { return heli::HeliInit(a); }
#endif
// for the sea plugin (water_physics.cpp): this vehicle meets the water here, not as a car
extern "C" __declspec(dllexport) int BT_IsAircraft(uintptr_t veh) { return veh && heli::kindOf(mt::classOf(veh), nullptr) >= 0; }
