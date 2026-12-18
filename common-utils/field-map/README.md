# field-map

How to make the LiDAR static field map from the field CAD. All of this runs on a laptop, not the Nano.
The robot loads the 3D file, `jetson-nano/config/field_3d_<season>.yaml` (`LIDAR_STATIC_MAP_FILE` in
`lidarConstants.hpp`), and picks the slice at the LiDAR height itself at startup. The 2D file from step 3 is
only for viewing and for checking the slice warnings.

## Steps

| Step | Command | Input | Output |
|---|---|---|---|
| 1 | `scripts/step_to_obj.py` | field STEP | `config/field_meshes/<name>.obj` |
| 2 | `field_map_tool build` | `field_sources_<season>.yaml` + OBJ | `field_3d_<season>.yaml` |
| 3 (optional) | `field_map_tool slice` | `field_3d_<season>.yaml` | `field_map_<season>.yaml` |
| 4 (optional) | `field_map_tool probe` | `field_sources_<season>.yaml` | debug YAML at one height |
| 5 (optional) | `scripts/plot_field.py` | any of the YAMLs | PNG |

Commit the sources, 3D and override YAMLs. The OBJ is gitignored, so anyone who rebuilds runs step 1
again.

## Setup

- **field_map_tool** (C++). yaml-cpp comes from the `jetson-nano/external/yaml-cpp` submodule, so run
  `git submodule update --init --recursive` first. Build the `field_map_tool` target from `jetson-nano/`.
  A plain build skips it, so name the target:

  ```
  cmake -S . -B build && cmake --build build --target field_map_tool
  ```

- **step_to_obj.py** needs OpenCascade through conda:

  ```
  conda create -n fieldcad -c conda-forge python=3.11 ocp
  conda activate fieldcad
  ```

- **plot_field.py** needs `pip install matplotlib pyyaml`.
- **Windows:** take `C:\MinGW\bin` off PATH before running the Python scripts. Its DLLs crash numpy.

## 1. STEP to OBJ

Run from `jetson-nano/`. First list the parts to find the ones you want:

```
python ../common-utils/field-map/scripts/step_to_obj.py field.STEP --list parts.csv
```

`parts.csv` has every leaf part's path and bounding box. Then export only the rigid field elements
(goals, loaders, and so on), one OBJ group per part, in mm:

```
python ../common-utils/field-map/scripts/step_to_obj.py field.STEP \
  --out config/field_meshes/<name>.obj --include "*/276-9250-840_*" "*/276-9250-830_*"
```

Leave out game pieces, tiles, tape and the perimeter. Walls aren't taken from the CAD.

## 2. Write the sources file and build

Copy `jetson-nano/config/field_sources_2026_2027.yaml` for a new season and edit it:

| Key | What to set |
|---|---|
| `perimeter.half_width_in` | distance from field center to the inner wall face |
| `perimeter.height_in` | wall top above the tiles. The map stops here |
| `units` | units of the OBJ (`mm` from step 1) |
| `transform.up_axis` | the CAD's up axis |
| `transform.rotate_deg` | turn about up so +X points away from the red driver station |
| `transform.translate_in` | shift so the tile top is z = 0 and the center is x = y = 0 |
| `adjust` | optional. Moves parts matching `objects` (minus `exclude`) by `dz_in` to fix CAD seating. An entry matching nothing is an error |
| `sources` | one entry per element type: `name`, `file` (OBJ path, relative to the sources file or absolute), `objects` and `exclude` globs on part paths. Each OBJ `o` is one part and is cut on its own, a `g` inside an `o` stays in it. A source matching no triangles is an error |

Then, in `jetson-nano/config/`:

```
field_map_tool build field_sources_<season>.yaml -o field_3d_<season>.yaml
```

| Option | Default | What it does |
|---|---|---|
| `--tol` | 0.5 in | how much the section has to change before a new slice starts |
| `--max-step` | 0.5 in | height step used to scan for changes |
| `--min-slice` | 0.5 in | thinnest slice allowed |
| `--ray` | 12 in | visibility ray length. An element is kept only if a ray this long from its outline (straight out or at ±30°/±60°) reaches open field |

It prints each slice's height range and element count, plus how many cut outlines didn't close and
were dropped (a mesh that isn't watertight). Solids touching inside one `o` are kept, as one outline
around both if the shared face matches exactly, or one outline each.
Elements are numbered by position (x, then y), so a rebuild keeps their names.

## 3. Slice at the LiDAR height (optional)

The robot doesn't need this file. It makes the same slice the robot picks at startup, so you can plot it
and see the warnings below.

```
field_map_tool slice field_3d_<season>.yaml -o field_map_<season>.yaml
```

With no `--height` it uses `LIDAR_0_HEIGHT_IN` from `lidarConstants.hpp`. Pass `--height <in>` for any other
height (the second-LiDAR check is skipped then).

It warns:

- if the height is within `LIDAR_STATIC_EDGE_WARN_IN` (1 in) of a slice edge. Mount tolerance or tilt may
  see the next slice. The z = 0 edge doesn't count, below it is the floor.
- if `LIDAR_1_HEIGHT_IN` falls in another slice than `LIDAR_0_HEIGHT_IN`. `StaticLayer` holds one map.

It fails if no slice holds the height, for example above the wall top.

When a LiDAR mount height changes, the robot picks the new slice on its own. Rerun this to check the
warnings. A rebuild isn't needed. At startup `StaticLayer::load` gives the same edge warning, and also
gives the range past which a scan plane tilted `LIDAR_STATIC_TILT_WARN_DEG` leaves its slice. If the
map doesn't load it logs why.

## 4. Probe (debug)

```
field_map_tool probe field_sources_<season>.yaml -o probe.yaml --height 6
```

Cuts the meshes straight at one height. `probe.yaml` is the filtered section, `probe.yaml.raw.yaml` is
every loop per source before the visibility filter. Use it when an element is missing or looks wrong.
It takes the same `--tol` and `--ray` options as `build`.

## 5. Plot

```
python ../../common-utils/field-map/scripts/plot_field.py field_map_<season>.yaml map.png
python ../../common-utils/field-map/scripts/plot_field.py field_3d_<season>.yaml slices.png --heights 1 4 8
python ../../common-utils/field-map/scripts/plot_field.py probe.yaml probe.png --raw probe.yaml.raw.yaml --zoom -10 10 -10 10
```

A 2D file gives one map. A 3D file gives a grid with one panel per slice, or only the slices at
`--heights`. `--raw` draws the raw probe loops on top and `--zoom x0 x1 y0 y1` crops (inches).

## Per-venue wall offsets

Real fields don't match the ideal walls exactly. Measure the venue and add
`jetson-nano/config/field_overrides/<venue>.yaml`:

```
overrides:
  - name: south_wall
    dx: 0.0
    dy: 0.1
```

`name` is one of the walls (`south_wall`, `east_wall`, `north_wall`, `west_wall`), `dx`/`dy` are
inches. Elements can't be offset. Any other name fails the map load. Set the file in
`LIDAR_STATIC_VENUE_FILE`. Don't edit the generated YAMLs by hand.

## Code

| Path | What |
|---|---|
| `include/fieldMap.hpp` | types and functions |
| `src/slicer.cpp` | plane sections, visibility test, slices |
| `src/io.cpp` | OBJ/STL loading, sources file, 3D and 2D YAML |
| `src/main.cpp` | `field_map_tool` CLI |
| `scripts/step_to_obj.py` | STEP to OBJ |
| `scripts/plot_field.py` | PNGs |
