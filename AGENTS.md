# AGENTS.md -- Helicopter

A native Motor Town plugin: one DLL loaded by
[Plugin Loader](https://github.com/qxZap/mt-plugin-loader). Source is
`plugins/heli_main.cpp`. `include/` is a copy of the loader's headers; refresh it
from mt-plugin-loader when the api version changes.

## Build and test

`build.bat` (MSVC 2022 x64) writes `out\mt_plugin_AircraftLab.dll`. Install to
`MotorTown\Binaries\Win64\plugins\` with the game closed. There is no test suite: the
log `plugins\logs\AircraftLab\<timestamp>.log` in that folder is the check, so log what
you need to see in game.

## Rules

- The loader owns the ProcessEvent hook and engine discovery. Use `include/mt_plugin_api.h`,
  and never hook a vtable from a plugin.
- `process_event` only on the game thread (`run_on_game_thread`).
- Find fields by reflection (`api->field_offset`) and code by signature (`find_sig`), never
  by address. A missing field or signature logs a line and leaves the game vanilla.
- Never look a field up inside the frame: the loader rebuilds a field map on each call.
- Hardcoded offsets are the exception and need a `shortcut:` comment naming the limit.
- A plugin that moves a body belongs on the machine that simulates it: the driver's
  machine, or the server's if it has authority. The same check the Boats plugin uses
  (`Net_MovementOwnerPC`, then `HasAuthority`).

## This plugin

The flight model is the game's rigid body plus impulses: the lift is a share of the
helicopter's own weight (so it hovers at exactly one and its weight does not matter),
the nose is a spring, the roll is levelled by itself, and the rotors spin from the
engine's revs. It is not a rotor simulation, and the feel is the user's to change.

The lift needs the engine's ignition on, so a parked helicopter stays on the ground,
and the impulses act at the centre of mass, so the lift pushes straight up instead of
tipping it over.
