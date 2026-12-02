# SGS - Scenery Ground Service

[![Build SGS](https://github.com/Bold03/SGS/actions/workflows/build.yml/badge.svg)](https://github.com/Bold03/SGS/actions/workflows/build.yml)

SGS is a standalone X-Plane 11/12 plugin that adds callable ground-service
vehicles to custom sceneries. The first service type is **cargo / baggage**.
A vehicle patrols an ambient route, returns to its cargo base when called,
loads, drives to the aircraft stand, services the aircraft, and then returns.

This repository is the new SGS plugin. It does not modify or depend on the
existing SSA plugin.

## Status

Milestone M0/M1 is implemented:

- X-Plane plugin entry points, menu, floating panel, logging
- INI config scanner for dev configs and active scenery packs
- Cargo vehicle state machine:
  `AMBIENT -> TO_BASE -> LOADING -> DISPATCH -> SERVICE -> RETURN -> COOLDOWN`
- Placeholder cargo truck OBJ + PNG texture
- Call / Cancel / Reload controls and status/ETA display
- GitHub Actions build for Windows, Linux, and macOS

The placeholder model is intentionally simple and should be replaced with a
scenery-specific OBJ when the real WAFO layout is ready.

## Requirements

- X-Plane 11.55+ or X-Plane 12
- Windows x64, Linux x64, or macOS (universal build)
- X-Plane SDK 4.3.0 at build time

## Build

The supported build path is GitHub Actions. Push the repository and download
the `SGS-win_x64`, `SGS-lin_x64`, or `SGS-mac_x64` artifact from the workflow
run.

Local build:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DXPLANE_SDK_ROOT=/path/to/SDK
cmake --build build --config Release --parallel
ctest --test-dir build -C Release --output-on-failure
```

The build produces `SGS.xpl`. The `assets` folder is copied next to the built
plugin automatically.

## Install

Copy the platform folder to X-Plane:

```text
X-Plane 11/Resources/plugins/SGS/
  win_x64/SGS.xpl        (or lin_x64/SGS.xpl, mac_x64/SGS.xpl)
  assets/vehicles/cargo_truck.obj
  assets/vehicles/cargo_truck.png
  configs/dev/wafo/groundservice.ini
  SGS.log                (created at runtime)
```

The plugin root is detected by walking up from `SGS.xpl`, so the `assets` and
`configs` folders must stay next to the platform folder.

## Configuration

Scenery-specific config lives in:

```text
<Scenery Pack>/groundservice/groundservice.ini
```

For the first WAFO test, use the dev config instead:

```text
Resources/plugins/SGS/configs/dev/wafo/groundservice.ini
```

The plugin scans `Resources/plugins/SGS/configs/**/groundservice.ini`.
Dev configs are useful while WAFO is still an object-only WED project.

Minimal example:

```ini
[scenery]
name = WAFO
icao = WAFO
anchor = -2.203148085, 121.664925159
activation_radius = 5000

[service:cargo]
enabled = 1
label = Cargo / Baggage
vehicle_count = 1
base = -2.20360, 121.66490
stand = -2.20290, 121.66510
loading_time = 20
service_time = 45
cooldown = 15
travel_speed = 6.0
model = assets/vehicles/cargo_truck.obj

[route:cargo]
point = -2.20360, 121.66490
point = -2.20360, 121.66530
point = -2.20320, 121.66530
point = -2.20320, 121.66490
speed = 4.0
```

See [docs/AUTHORING.md](docs/AUTHORING.md) for every key, model requirements,
and the WED coordinate workflow.

## Panel and menu

The floating panel shows:

- active scenery and service
- current state (`Ambient patrol`, `Returning to base`, `Loading cargo`,
  `Driving to stand`, `Servicing aircraft`, `Cooldown`)
- how many vehicles are active
- ETA until the vehicle is available again

Buttons:

- **CALL** - request the primary service
- **CANCEL** - send active vehicles back to base
- **RELOAD** - re-read all configs without restarting X-Plane

The same actions are available under `Plugins -> SGS`.

## Logs

SGS writes both to X-Plane's `Log.txt` and to:

```text
Resources/plugins/SGS/SGS.log
```

Every line starts with `[SGS]`. Config parse errors, model load failures, and
state transitions are logged there.

## What is still placeholder

- WAFO coordinates are a small rectangle around the terminal anchor
  `-2.203148085, 121.664925159`.
- The cargo truck is a generated box model.
- Only the primary service is exposed on the panel; multiple service runtimes
  already load, but panel tabs/selectors come in a later milestone.
- Vehicles use a direct line when returning to base. Route-aware return paths
  come later.

## Repository layout

```text
src/core/        INI parser, config model, geo helpers (no XPLM)
src/plugin/      X-Plane plugin, panel, vehicle, logger
assets/          Placeholder OBJ/PNG
configs/dev/     Dev config used before a scenery is exported
sample_scenery/  Example config for scenery authors
tests/           Pure C++ core tests
docs/            Authoring and config reference
```
