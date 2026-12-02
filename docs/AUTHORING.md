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
| `stand` | required | `lat,lon` where the aircraft is served |
| `stand_heading` | `0` | Model heading while servicing |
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

### `[route:<id>]`

A closed loop driven while the vehicle is not called. If omitted, the vehicle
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

- `AMBIENT`: drives the closed route or waits at base.
- `TO_BASE`: drives directly to `base`.
- `LOADING`: stationary for `loading_time`.
- `DISPATCH`: drives directly to `stand`.
- `SERVICE`: stationary for `service_time`.
- `RETURN`: drives directly back to `base`.
- `COOLDOWN`: stationary for `cooldown`, then back to `AMBIENT`.

CANCEL sends an active vehicle to `RETURN`, then `COOLDOWN`.

## Packaging checklist

- `groundservice/groundservice.ini` is inside the scenery pack folder.
- Coordinates are real WED coordinates, not the placeholder ones.
- The pack is enabled in `scenery_packs.ini` and appears above global airports.
- The model loads in X-Plane (check `Log.txt` for `[SGS]` errors).
- `anchor` is within `activation_radius` of where the aircraft parks.
- The ambient route and stand do not cut through buildings if that matters for
  your layout; M1 uses straight lines between points.

## Troubleshooting

Check `Resources/plugins/SGS/SGS.log` first. Typical messages:

- `Config error: ...` - INI syntax or a missing required key.
- `Model not found ...` - path resolution failed.
- `failed to load model: ...` - OBJ is missing or malformed.
- `No scenery config within activation radius` - move the aircraft closer to
  `anchor`, or increase `activation_radius`.

Press **RELOAD** after editing a config; no X-Plane restart is needed.
