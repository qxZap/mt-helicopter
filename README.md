# Helicopter

Flight for Motor Town: planes and helicopters as ordinary vehicles, with one plugin that does the flying.

It has collective and throttle, rudder, flaps, brakes and gear, an instrument panel, engine sound, cargo and a cabin to
walk in, aircraft garages, and water landings by the parts that touch the water. The code is in `plugins/heli*.hpp` and
`plugins/flight*.hpp`; `plugins/heli_main.cpp` is the DLL.

Settings: `Binaries\Win64\plugins\aircraft.ini`. The aircraft themselves are vehicles in a mod pak, not in this repository.

## Install

Needs [Plugin Loader](https://github.com/qxZap/mt-plugin-loader) (`version.dll`) in `MotorTown\Binaries\Win64\`.
Put `mt_plugin_AircraftLab.dll` in `MotorTown\Binaries\Win64\plugins\`, on a server too.

## Build

`build.bat` (MSVC 2022, x64) writes `out\mt_plugin_AircraftLab.dll`.
