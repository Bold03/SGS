# SGS Scenery Authoring

This guide is for scenery authors who want callable ground-service vehicles at
their airport.

## Folder layout

Put the config in the scenery pack, next to `Earth nav data`:

```text
My Airport/
  Earth nav data/
  objects/
  groundservice/
    groundservice.ini
    models/            (optional, scenery-specific OBJ)
```

The plugin finds configs by reading the active
`Custom Scenery/scenery_packs.ini`, in order, and checking each pack for
`groundservice/groundservice.ini` (or `GroundService/groundservice.ini`).

A dev config can also live under:

```text
Resources/plugins/SGS/configs/<name>/groundservice.ini
```

Dev configs are scanned recursively and are useful before the airport is
exported from WED. Do not ship a dev config for an airport that already has a
scenery config, or the plugin will see two configs for the same place.

## Coordinates from WED

1. Open the airport in WED.
2. Move the mouse to the cargo base / stand.
3. Read latitude and longitude from the bottom status bar.
4. Use at least 6 decimal places.

`anchor` is the point used to decide whether the config belongs to the current
airport. `base` is where the vehicle loads, and `stand` is where it serves the
aircraft.

All coordinates are decimal degrees, latitude first:

```ini
base = -2.20360, 121.66490
```

`base_lat` / `base_lon` and `stand_lat` / `stand_lon` are also accepted.

## Full config reference

### `[scenery]`

| Key | Default | Meaning |
| --- | --- | --- |
| `name` | `SGS Scenery` | Name shown on the panel and in logs |
| `icao` | `name` | Airport ident |
| `anchor` | first service base | `lat,lon` used for airport matching |
| `activation_radius` | `8000` | Metres from anchor where the config becomes active |

### `[service:<id>]`

`<id>` is a short lower-case identifier, for example `cargo`. Several service
sections can exist; M1 controls the first enabled service from the panel, but
all enabled services are loaded and rendered.

| Key | Default | Meaning |
| --- | --- | --- |
| `enabled` | `1` | Load this service |
| `label` | `<id>` | Human-readable name |
| `vehicle_count` | `1` | Number of vehicles (1-16) |
| `base` | required | `lat,lon` of the cargo base / loading point |
| `base_heading` | `0` | Model heading while parked at base |
| `stand` | required | `lat,lon` fallback service point |
| `stand_heading` | `0` | Model heading while servicing (fallback) |
| `use_aircraft_position` | `1` | Compute the service point from the live aircraft position and heading |
| `service_offset_right` | `8` | Metres to starboard of the aircraft (negative = port) |
| `service_offset_aft` | `4` | Metres behind the aircraft centre |
| `service_heading_offset` | `0` | Vehicle heading relative to the aircraft heading |
| `approach_distance` | `8` | Metres of straight final approach aligned with the parking heading; `0` disables it |
| `maneuver_distance` | `24` | Metres before the parking spot where the final smooth turn-around starts; `0` keeps only the straight approach |
| `maneuver_radius` | `8` | Turn radius in metres for the smooth parking manoeuvre (2–30) |

### Car-simulator dynamics

Kinematic visual effects layered on the smooth motion (the vehicle still follows its route exactly; no rigid-body physics):

| Key | Default | Meaning |
|---|---|---|
| `dynamics` | `1` | Enable slip angle / weight transfer / steering / FFB computation |
| `physics` | `0` | Kinematic-bicycle motion mode: position + yaw integrated with `src/core/KinematicBicycle.h` + slip + weight instead of direct path tracking; precise parking still snapped; `physics=0` keeps kinematic |
| `slip_angle_factor` | `0.35` | How much body slip (`slipAngle`) is rendered as body yaw (0–1) |
| `max_slip_angle` | `12` | Clamp on slip angle in degrees |
| `weight_transfer` | `1.0` | Overall scale for pitch/roll (0–3) |
| `pitch_per_accel` | `0.35` | Nose-up under accel, nose-down under braking (deg per m/s²) |
| `roll_per_accel` | `0.45` | Body roll in corners (deg per m/s²) |
| `max_pitch` | `3` | Clamp on body pitch (deg) |
| `max_roll` | `4` | Clamp on body roll (deg) |
| `steering_ratio` | `14` | Steering-wheel angle ÷ road-wheel angle (1–40) |
| `max_wheel_angle` | `32` | Clamp on front-wheel angle (deg) |
| `wheelbase` | `3.5` | Wheelbase in metres for steering-angle math |
| `ffb_gain` | `1.0` | Scale for computed `ffbTorque` |

**Slip angle** = body yaw vs actual travel direction, applied as a rendered yaw offset. **Weight transfer** = body `pitch`/`roll` from longitudinal and lateral acceleration. **Steering ratio** computes `wheelAngle` → `steeringWheelAngle`. **Force feedback**: `ffbTorque` (−1..1, proportional + aligning torque + damping) is **computed but not emitted** — this plugin renders a scenery instance, has no connection to a steering wheel, and X-Plane has no FFB API for added instances.
| `traffic_route` | empty | Default named lane for every drive leg |
| `route_to_cargo` | `traffic_route` | Lane from the current position to `base` |
| `route_to_stand` | `traffic_route` | Lane from `base` to the aircraft |
| `route_return` | `traffic_route` | Lane from the aircraft back to `base` |
| `route_ambient` | `traffic_route` | Lane driven while the vehicle is not called |
| `route_direction` | `auto` | `auto`, `forward`, or `reverse` |
| `loading_time` | `20` | Seconds spent loading at base |
| `service_time` | `45` | Seconds spent servicing the aircraft |
| `cooldown` | `10` | Seconds at base before the vehicle can be called again |
| `travel_speed` | `6.0` | Metres per second when dispatched/returning |
| `ambient_speed` | `4.0` | Metres per second on the ambient route |
| `model` | `assets/vehicles/cargo_truck.obj` | OBJ path |
| `model_heading_offset` | `0` | Added to travel headings to align the model |

Model paths are resolved in this order:

1. absolute path, if it exists
2. path relative to the config folder
3. path relative to the plugin folder
4. `assets/vehicles/<path>` inside the plugin folder

`builtin:cargo_truck` is shorthand for the plugin's
`assets/vehicles/cargo_truck.obj`.

### `[traffic:<name>]`

A named lane through the airport. Vehicles join the lane at the nearest point,
follow it in the requested direction, then detach at the point nearest their
target and drive the final leg individually. Several lanes can be defined; the
service section chooses which lane to use for each leg.

| Key | Default | Meaning |
| --- | --- | --- |
| `type` | `loop` | `loop` (closed) or `path` (open, one-way in point order) |
| `point` | none | `lat,lon`; repeat for every lane point |
| `speed` | `4.0` | Metres per second while patrolling this lane in ambient mode |

Example:

```ini
[traffic:apron]
type = loop
speed = 4.0
point = -2.20313590, 121.66469366
point = -2.203050, 121.664580
point = -2.202880, 121.664760
point = -2.202960, 121.664840
```

To approach the cargo and the aircraft from different sides, define more lanes
and name them per leg:

```ini
traffic_route = apron
route_to_cargo = apron_west
route_to_stand = apron_east
route_return = apron_east
route_ambient = apron
```

If a named lane does not exist, the plugin logs a warning and uses a direct
path for that leg.

Lane `speed` only controls the ambient patrol. Service legs (to cargo, to stand,
and return) use the service's `travel_speed`.

### `[route:<id>]`

Legacy closed loop driven while the vehicle is not called. It is used only when
no `route_ambient` / `traffic_route` lane is configured. If omitted, the vehicle
waits at `base`. The route does not have to include `base`; the vehicle drives
from wherever it is to the first point.

| Key | Default | Meaning |
| --- | --- | --- |
| `point` | none | `lat,lon`; repeat for every route point |
| `speed` | `ambient_speed` | Metres per second on this route |

Example:

```ini
[route:cargo]
point = -2.20360, 121.66490
point = -2.20360, 121.66530
point = -2.20320, 121.66530
point = -2.20320, 121.66490
speed = 4.0
```

## Model requirements

- X-Plane OBJ8 format.
- Authored in metres, with the wheel contact patch at `Y = 0`.
- Forward direction is `-Z` (north) for `model_heading_offset = 0`.
- If the model faces another way, set `model_heading_offset` to rotate it.
  For example, a model facing `+Z` needs `model_heading_offset = 180`.
- Keep the origin near the centre of the vehicle footprint.
- Textures can be PNG or DDS and must sit next to the OBJ or on the X-Plane
  texture path.

The placeholder truck in `assets/vehicles/` is a valid example.

## State machine

```text
AMBIENT  --call-->  TO_BASE  -->  LOADING  -->  DISPATCH  -->  SERVICE
   ^                                                              |
   |                                                              v
   +------------------ COOLDOWN  <--  RETURN  <-------------------+
```

- `AMBIENT`: drives the ambient traffic lane (or legacy `[route:<id>]` loop).
- `TO_BASE`: follows the cargo lane, then drives the final leg to `base`.
- `LOADING`: stationary for `loading_time`.
- `DISPATCH`: follows the stand lane, then detaches and drives individually to
  the aircraft service point.
- `SERVICE`: stationary for `service_time`.
- `RETURN`: follows the return lane, then drives the final leg back to `base`.
- `COOLDOWN`: stationary for `cooldown`, then back to `AMBIENT`.

CANCEL sends an active vehicle to `RETURN`, then `COOLDOWN`.

## Packaging checklist

- `groundservice/groundservice.ini` is inside the scenery pack folder.
- Coordinates are real WED coordinates, not the placeholder ones.
- The pack is enabled in `scenery_packs.ini` and appears above global airports.
- The model loads in X-Plane (check `Log.txt` for `[SGS]` errors).
- `anchor` is within `activation_radius` of where the aircraft parks.
- Traffic lanes stay on paved areas and do not cut through buildings or parked
  aircraft; the final join/detach legs are deliberately short.
- If you use `use_aircraft_position = 1`, keep `stand` set as a sensible
  fallback for when no aircraft is loaded.

## Troubleshooting

Check `Resources/plugins/SGS/SGS.log` first. Typical messages:

- `Config error: ...` - INI syntax or a missing required key.
- `Model not found ...` - path resolution failed.
- `failed to load model: ...` - OBJ is missing or malformed.
- `No scenery config within activation radius` - move the aircraft closer to
  `anchor`, or increase `activation_radius`.

Press **RELOAD** after editing a config; no X-Plane restart is needed.
