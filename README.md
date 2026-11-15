# Helicopter

A vehicle that flies.

The throttle is the collective: hold it to climb, let it go to sink slowly, and
in between it hovers -- the lift is a share of the helicopter's own weight, so
its weight does not matter. The brake dips the nose and the nose eases back up on
its own; the roll is levelled by itself, so it can be flown with a keyboard. The
steering yaws it. It lands on its skids: they are wheels.

The main rotor spins about its vertical axis from the engine's revs; the tail
rotor spins about its own. The flight runs where the body is simulated -- the
driver's machine, or the server's if it has authority -- so on a dedicated
server the plugin has to be installed there too.

Settings: `Binaries\Win64\plugins\helicopter.ini`, `[Helicopters] Vehicles` (the
class-name words that mean "helicopter"), `Lift`, `LiftDesc`, `LiftRate`,
`PitchPower` / `PitchMax` / `PitchRate`, `YawPower` / `YawMax`, `LevelRoll`,
`RotorSpin`, `MainRotor`, `TailRotor`, `Mass`.

## Install

Needs [Plugin Loader](https://github.com/qxZap/mt-plugin-loader) (`version.dll`) in
`MotorTown\Binaries\Win64\`. Put `mt_plugin_Helicopter.dll` in
`MotorTown\Binaries\Win64\plugins\`.

The helicopter itself is a vehicle: a Kuda-based row with a low-poly body, the
rotors as wheel parts and a bay on the quay.

## Build

`build.bat` (MSVC 2022, x64) writes `out\mt_plugin_Helicopter.dll`.
