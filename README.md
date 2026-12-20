# Piston Mesher

Rust + WebAssembly 3D volumetric finite-element mesher for piston CAD surfaces.

The app loads a built-in 86 mm `mbd-rust` engine piston (bore 86 mm, OD 85.9 mm, skirt height 55 mm, compression height 32 mm, 20 mm wrist-pin bore, ring grooves, under-crown cavity, slipper cutouts) and generates a positive-volume all-hex mesh by default. **HEX8** (`C3D8`) is selected on load. **HEX20** (`C3D20`), **TET4** (`C3D4`), and **TET10** (`C3D10`) remain available for structural FEA and Craig–Bampton reduction.

When Piston CAD and Piston Mesher are served from the same origin, **Sync from CAD** and **Auto-sync from CAD** pull the latest watertight STL from the shared IndexedDB handoff (`cae-suite-sync-v1` / `handoff` / `cad-to-mesher`) and remesh. Live updates arrive on `BroadcastChannel("cae-suite-sync-v1")`.

The hex mesher builds a Cartesian grid, classifies interior cells, repairs non-pillowable voxel contacts, inserts a boundary pillow layer when it stays valid, then smooths and projects boundary nodes onto the CAD surface with a positive scaled-Jacobian guard.

## System Architecture

![Rust CAE/MBD Whole-System Architecture](docs/figures/whole_system_architecture.svg)

This repository is part of a four-repository Rust CAE/MBD suite:

1. [rust-piston-cad](https://github.com/shvyac/rust-piston-cad) — Stage 1 — 3D parametric CAD
2. **[rust-piston-mesher](https://github.com/shvyac/rust-piston-mesher)** (this repository) — Stage 2 — 3D hexahedral / tetrahedral mesher
3. [mbd-rust](https://github.com/shvyac/mbd-rust) — Stage 3 — 3D FE Craig–Bampton reduction and MBD solver
4. [rust-piston-post](https://github.com/shvyac/rust-piston-post) — Stage 4 — 3D CAE/MBD post-processor

## Run

```bash
cargo test -p piston-mesher-core
cargo clippy -p piston-mesher-core --all-targets -- -D warnings
npm install
npm run build
npm run preview
```

`npm run build` rebuilds the WASM package with `wasm-pack` when it is available, then builds the Vite frontend.

## Exports

- CalculiX / Abaqus `.inp` with `CROWN`, `WRIST_PIN`, and `SKIRT` node sets
- Gmsh `.msh` v2.2
- VTK legacy unstructured grid
- FE/MBD JSON for downstream `mbd-rust` reduction

Units are millimetres. Default material is AlSi at 2700 kg/m³.
