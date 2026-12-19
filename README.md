# Piston Mesher

Rust + WebAssembly 3D volumetric finite-element mesher for piston CAD surfaces.

The app loads a built-in 86 mm `mbd-rust` engine piston (bore 86 mm, OD 85.9 mm, skirt height 55 mm, compression height 32 mm, 20 mm wrist-pin bore, ring grooves, under-crown cavity, slipper cutouts) and generates a positive-volume all-hex mesh by default. **HEX8** (`C3D8`) is selected on load. **HEX20** (`C3D20`), **TET4** (`C3D4`), and **TET10** (`C3D10`) remain available for structural FEA and Craig–Bampton reduction.

The hex mesher builds a Cartesian grid, classifies interior cells, repairs non-pillowable voxel contacts, inserts a boundary pillow layer when it stays valid, then smooths and projects boundary nodes onto the CAD surface with a positive scaled-Jacobian guard.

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
