# AFM Surface modeling
> Developed for the [Weber Microscopy Group](https://github.com/Weber-Microscopy-Group).

Model an AFM surface scan given the surfaces of the sample and probe.

Meshes (`.stl`) of the sample (reference) and probe are converted into surfaces,
keeping only the faces visible from above.
The probe is then placed over each point of the reference and lowered until it makes contact,
producing the surface the AFM would measure.

+ The point of the probe placed over each measurement location is its **anchor**,
which defaults to the center of the probe's bounding box.

## CLI

### Install
The CLI requires the `cli` feature.
```console
cargo install --path <path/to/bric_afm_surface_modeling> --features cli
```

### Use
Run with `--help` for all options.

Convert `.stl` files to `.surface` files, which load faster:
```console
bric_afm_surface_modeling to-surface "scans/*.stl"
```

Probe a reference with a probe. Inputs may be `.stl` or `.surface` files.
```console
bric_afm_surface_modeling probe -r sample.stl -p tip.surface -o trace.stl
```
+ `-g <N>`: Measure on an `N` x `N` grid over the reference, instead of at each of its vertices.
+ `-s <SCALE>`: Scale the probe.
+ `--anchor-offset <DX> <DY>`: Offset the anchor from the center of the probe's bounding box.

## Library
```rust
use bric_afm_surface_modeling::{geometry::Surface, stl};
use std::fs::File;

// Coordinate frames of each surface.
struct Sample;
struct Tip;

let sample = stl::load_stl::<_, Sample>(File::open("sample.stl").unwrap())
    .unwrap()
    .build()
    .unwrap();
let tip = Surface::<Tip>::load("tip.surface").unwrap();

let trace = sample.height_probe(&tip, &tip.center()).unwrap();
stl::save_stl(&trace, "trace.stl").unwrap();
```
