//! Cartesian grid-projection all-hex mesher (HEX8 / HEX20).

use crate::bvh::TriBvh;
use crate::math::Vec3;
use crate::mesh::{ElementOrder, VolumeMesh, HEX20_MIDS, HEX_FACES};
use crate::mesher::{MeshBuild, MeshParams};
use crate::surface::SurfaceMesh;
use std::collections::{HashMap, HashSet};

const MIN_SJ: f64 = 0.02;

pub fn generate_hex_mesh(surface: &SurfaceMesh, params: &MeshParams) -> Result<MeshBuild, String> {
    let bvh = surface.build_bvh();
    let cad_volume = surface.volume().abs();
    if cad_volume < 1e-6 {
        return Err("Surface mesh volume is degenerate".into());
    }

    let mut h = params.target_size.clamp(1.5, 20.0);
    h = enforce_hex_cap(surface.aabb().diagonal(), cad_volume, h);

    let (mut nodes, mut hexes) = voxel_hexes(surface, &bvh, h)?;
    if hexes.is_empty() {
        return Err("Hex mesher produced no interior cells; try a smaller element size".into());
    }
    if params.snap_boundary {
        pillow_boundary(&mut nodes, &mut hexes, h);
    }

    let mut boundary = classify_hex_boundary(nodes.len(), &hexes);
    let rounds = 16;
    for _ in 0..rounds {
        if params.snap_boundary {
            project_boundary(&mut nodes, &hexes, &boundary, &bvh, h);
            boundary = classify_hex_boundary(nodes.len(), &hexes);
        }
        smooth_hex_mesh(
            &mut nodes,
            &hexes,
            &boundary,
            &bvh,
            1,
            params.snap_boundary,
        );
    }
    if params.snap_boundary {
        boundary = classify_hex_boundary(nodes.len(), &hexes);
        project_boundary(&mut nodes, &hexes, &boundary, &bvh, h);
    }
    untangle_interior(&mut nodes, &hexes, &boundary);
    if params.snap_boundary {
        boundary = classify_hex_boundary(nodes.len(), &hexes);
        project_boundary(&mut nodes, &hexes, &boundary, &bvh, h);
    }
    improve_hex_quality(&mut nodes, &hexes, &boundary);
    repair_hexes(&mut nodes, &hexes);

    let (nodes, hexes, boundary) = compact_hex_mesh(nodes, hexes);
    if hexes.is_empty() {
        return Err("All hexahedra were discarded during cleanup".into());
    }
    if hexes
        .iter()
        .any(|hx| hex_scaled_jacobian(&nodes, hx) <= 0.0 || hex_volume(&nodes, hx) <= 0.0)
    {
        return Err("Hex mesher could not keep every element positively oriented".into());
    }

    let mut mesh = VolumeMesh {
        nodes,
        tets: Vec::new(),
        hexes,
        elements: Vec::new(),
        order: ElementOrder::Hex8,
        boundary_nodes: boundary,
    };
    if params.order == ElementOrder::Hex20 {
        promote_to_hex20(&mut mesh, &bvh, params.snap_boundary);
    } else {
        mesh.elements = mesh.hexes.iter().map(|hx| hx.to_vec()).collect();
        mesh.order = ElementOrder::Hex8;
    }

    Ok(MeshBuild {
        mesh,
        effective_h: h,
        cad_volume_mm3: cad_volume,
    })
}

fn enforce_hex_cap(diag: f64, volume: f64, mut h: f64) -> f64 {
    const MAX_HEX: f64 = 80_000.0;
    loop {
        let est = (volume / (h * h * h)).max(1.0);
        let lattice = (diag / h).powi(3);
        if est <= MAX_HEX && lattice <= 200_000.0 {
            break;
        }
        h *= 1.12;
        if h > 20.0 {
            break;
        }
    }
    h
}

struct VoxelGrid {
    origin: Vec3,
    dx: f64,
    dy: f64,
    dz: f64,
    nx: usize,
    ny: usize,
    nz: usize,
    inside: Vec<bool>,
}

impl VoxelGrid {
    fn idx(&self, i: usize, j: usize, k: usize) -> usize {
        (k * self.ny + j) * self.nx + i
    }

    fn get(&self, i: isize, j: isize, k: isize) -> bool {
        if i < 0 || j < 0 || k < 0 {
            return false;
        }
        let (i, j, k) = (i as usize, j as usize, k as usize);
        i < self.nx && j < self.ny && k < self.nz && self.inside[self.idx(i, j, k)]
    }

    fn set(&mut self, i: usize, j: usize, k: usize, value: bool) {
        let id = self.idx(i, j, k);
        self.inside[id] = value;
    }

    fn centroid(&self, i: usize, j: usize, k: usize) -> Vec3 {
        Vec3::new(
            self.origin.x + (i as f64 + 0.5) * self.dx,
            self.origin.y + (j as f64 + 0.5) * self.dy,
            self.origin.z + (k as f64 + 0.5) * self.dz,
        )
    }

    fn h(&self) -> f64 {
        self.dx.min(self.dy).min(self.dz)
    }
}

fn voxel_hexes(surface: &SurfaceMesh, bvh: &TriBvh, h: f64) -> Result<(Vec<Vec3>, Vec<[u32; 8]>), String> {
    let bb = surface.aabb().pad(0.55 * h);
    let origin = bb.min;
    let ext = bb.extent();
    let nx = ((ext.x / h).ceil() as usize).max(1);
    let ny = ((ext.y / h).ceil() as usize).max(1);
    let nz = ((ext.z / h).ceil() as usize).max(1);
    let dx = ext.x / nx as f64;
    let dy = ext.y / ny as f64;
    let dz = ext.z / nz as f64;
    let cell_h = dx.min(dy).min(dz);

    let mut grid = VoxelGrid {
        origin,
        dx,
        dy,
        dz,
        nx,
        ny,
        nz,
        inside: vec![false; nx * ny * nz],
    };
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                if cell_inside(bvh, grid.centroid(i, j, k), cell_h) {
                    grid.set(i, j, k, true);
                }
            }
        }
    }
    repair_voxel_topology(&mut grid, bvh);

    let node_id = |i: usize, j: usize, k: usize| -> u32 {
        ((k * (ny + 1) + j) * (nx + 1) + i) as u32
    };
    let mut nodes = Vec::with_capacity((nx + 1) * (ny + 1) * (nz + 1));
    for k in 0..=nz {
        for j in 0..=ny {
            for i in 0..=nx {
                nodes.push(Vec3::new(
                    origin.x + i as f64 * dx,
                    origin.y + j as f64 * dy,
                    origin.z + k as f64 * dz,
                ));
            }
        }
    }

    let mut hexes = Vec::new();
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                if !grid.inside[grid.idx(i, j, k)] {
                    continue;
                }
                hexes.push([
                    node_id(i, j, k),
                    node_id(i + 1, j, k),
                    node_id(i + 1, j + 1, k),
                    node_id(i, j + 1, k),
                    node_id(i, j, k + 1),
                    node_id(i + 1, j, k + 1),
                    node_id(i + 1, j + 1, k + 1),
                    node_id(i, j + 1, k + 1),
                ]);
            }
        }
    }
    if hexes.is_empty() {
        return Err("No grid cells classified inside the CAD solid".into());
    }
    let (nodes, hexes, _) = compact_hex_mesh(nodes, hexes);
    Ok((nodes, hexes))
}

fn count_saddles(grid: &VoxelGrid) -> usize {
    let mut n = 0usize;
    let check = |f: [bool; 4]| (f[0] && f[3] && !f[1] && !f[2]) || (f[1] && f[2] && !f[0] && !f[3]);
    for k in 0..grid.nz {
        for j in 0..=grid.ny {
            for i in 0..=grid.nx {
                if check([
                    grid.get(i as isize - 1, j as isize - 1, k as isize),
                    grid.get(i as isize, j as isize - 1, k as isize),
                    grid.get(i as isize - 1, j as isize, k as isize),
                    grid.get(i as isize, j as isize, k as isize),
                ]) {
                    n += 1;
                }
            }
        }
    }
    for k in 0..=grid.nz {
        for j in 0..grid.ny {
            for i in 0..=grid.nx {
                if check([
                    grid.get(i as isize - 1, j as isize, k as isize - 1),
                    grid.get(i as isize, j as isize, k as isize - 1),
                    grid.get(i as isize - 1, j as isize, k as isize),
                    grid.get(i as isize, j as isize, k as isize),
                ]) {
                    n += 1;
                }
            }
        }
    }
    for k in 0..=grid.nz {
        for j in 0..=grid.ny {
            for i in 0..grid.nx {
                if check([
                    grid.get(i as isize, j as isize - 1, k as isize - 1),
                    grid.get(i as isize, j as isize, k as isize - 1),
                    grid.get(i as isize, j as isize - 1, k as isize),
                    grid.get(i as isize, j as isize, k as isize),
                ]) {
                    n += 1;
                }
            }
        }
    }
    n
}

fn count_pinched(grid: &VoxelGrid) -> usize {
    let mut n = 0usize;
    for k in 0..=grid.nz {
        for j in 0..=grid.ny {
            for i in 0..=grid.nx {
                let mut cells = Vec::new();
                for dk in [-1isize, 0] {
                    for dj in [-1isize, 0] {
                        for di in [-1isize, 0] {
                            let c = (i as isize + di, j as isize + dj, k as isize + dk);
                            if grid.get(c.0, c.1, c.2) {
                                cells.push(c);
                            }
                        }
                    }
                }
                if cells.len() >= 2 && face_components(&cells).len() > 1 {
                    n += 1;
                }
            }
        }
    }
    n
}

fn cell_inside(bvh: &TriBvh, c: Vec3, h: f64) -> bool {
    if bvh.contains(c) {
        return true;
    }
    // Recover thin walls whose centroid sits just outside the solid.
    let d = bvh.unsigned_distance(c);
    if d > 0.22 * h {
        return false;
    }
    bvh.signed_distance(c) < 0.18 * h
}

/// Remove checkerboard / vertex-pinch contacts so the voxel boundary can be pillowed.
fn repair_voxel_topology(grid: &mut VoxelGrid, bvh: &TriBvh) {
    for _ in 0..16 {
        let mut changed = false;
        changed |= repair_saddle_edges(grid, bvh);
        changed |= repair_pinched_vertices(grid, bvh);
        if !changed {
            break;
        }
    }
    repair_opposing_faces(grid, bvh);
    recover_solid_cells(grid, bvh);
}

/// Put back CAD-interior cells when doing so keeps the boundary pillowable.
fn recover_solid_cells(grid: &mut VoxelGrid, bvh: &TriBvh) {
    let h = grid.h();
    for _ in 0..4 {
        let mut added = false;
        for k in 0..grid.nz {
            for j in 0..grid.ny {
                for i in 0..grid.nx {
                    if grid.inside[grid.idx(i, j, k)] {
                        continue;
                    }
                    let sd = bvh.signed_distance(grid.centroid(i, j, k));
                    if sd >= 0.12 * h {
                        continue;
                    }
                    grid.set(i, j, k, true);
                    if count_saddles(grid) == 0
                        && count_pinched(grid) == 0
                        && count_opposing_vertices(grid) == 0
                    {
                        added = true;
                    } else {
                        grid.set(i, j, k, false);
                    }
                }
            }
        }
        if !added {
            break;
        }
    }
}

/// Voxel stair-steps can put opposite boundary faces on one vertex.
/// A single pillow offset cannot sit inside the solid for both faces, so
/// flip the least damaging adjacent cell until those vertices disappear.
fn repair_opposing_faces(grid: &mut VoxelGrid, bvh: &TriBvh) {
    for _ in 0..80 {
        let before = count_opposing_vertices(grid);
        if before == 0 {
            return;
        }
        let mut best: Option<(usize, usize, usize, bool, usize, f64)> = None;
        for k in 0..=grid.nz {
            for j in 0..=grid.ny {
                for i in 0..=grid.nx {
                    if !vertex_opposing(grid, i, j, k) {
                        continue;
                    }
                    for dk in [-1isize, 0] {
                        for dj in [-1isize, 0] {
                            for di in [-1isize, 0] {
                                let ci = i as isize + di;
                                let cj = j as isize + dj;
                                let ck = k as isize + dk;
                                if ci < 0 || cj < 0 || ck < 0 {
                                    continue;
                                }
                                let (ci, cj, ck) = (ci as usize, cj as usize, ck as usize);
                                if ci >= grid.nx || cj >= grid.ny || ck >= grid.nz {
                                    continue;
                                }
                                let was = grid.inside[grid.idx(ci, cj, ck)];
                                grid.set(ci, cj, ck, !was);
                                let after = count_opposing_vertices(grid);
                                let sd = bvh.signed_distance(grid.centroid(ci, cj, ck));
                                // Prefer flips that agree with the CAD sign.
                                let penalty = if !was { sd.max(0.0) } else { (-sd).max(0.0) };
                                grid.set(ci, cj, ck, was);
                                // Prefer adding a cell over deleting solid material.
                                let penalty = penalty + if was { 2.0 * grid.h() } else { 0.0 };
                                if after < before
                                    && best
                                        .map(|(_, _, _, _, best_after, best_pen)| {
                                            after < best_after
                                                || (after == best_after && penalty < best_pen)
                                        })
                                        .unwrap_or(true)
                                {
                                    best = Some((ci, cj, ck, !was, after, penalty));
                                }
                            }
                        }
                    }
                }
            }
        }
        let Some((i, j, k, value, _, _)) = best else {
            return;
        };
        grid.set(i, j, k, value);
    }
}

fn count_opposing_vertices(grid: &VoxelGrid) -> usize {
    let mut n = 0usize;
    for k in 0..=grid.nz {
        for j in 0..=grid.ny {
            for i in 0..=grid.nx {
                if vertex_opposing(grid, i, j, k) {
                    n += 1;
                }
            }
        }
    }
    n
}

fn vertex_opposing(grid: &VoxelGrid, i: usize, j: usize, k: usize) -> bool {
    let mut pos = [false; 3];
    let mut neg = [false; 3];
    for db in [-1isize, 0] {
        for da in [-1isize, 0] {
            let left = grid.get(i as isize - 1, j as isize + da, k as isize + db);
            let right = grid.get(i as isize, j as isize + da, k as isize + db);
            if left && !right {
                pos[0] = true;
            }
            if !left && right {
                neg[0] = true;
            }

            let back = grid.get(i as isize + da, j as isize - 1, k as isize + db);
            let front = grid.get(i as isize + da, j as isize, k as isize + db);
            if back && !front {
                pos[1] = true;
            }
            if !back && front {
                neg[1] = true;
            }

            let below = grid.get(i as isize + da, j as isize + db, k as isize - 1);
            let above = grid.get(i as isize + da, j as isize + db, k as isize);
            if below && !above {
                pos[2] = true;
            }
            if !below && above {
                neg[2] = true;
            }
        }
    }
    (pos[0] && neg[0]) || (pos[1] && neg[1]) || (pos[2] && neg[2])
}

fn repair_saddle_edges(grid: &mut VoxelGrid, bvh: &TriBvh) -> bool {
    let mut changed = false;
    // Edges parallel to Z.
    for k in 0..grid.nz {
        for j in 0..=grid.ny {
            for i in 0..=grid.nx {
                let cells = [
                    (i as isize - 1, j as isize - 1, k as isize),
                    (i as isize, j as isize - 1, k as isize),
                    (i as isize - 1, j as isize, k as isize),
                    (i as isize, j as isize, k as isize),
                ];
                changed |= resolve_diagonal_pair(grid, bvh, cells, [0, 3], [1, 2]);
            }
        }
    }
    // Edges parallel to Y.
    for k in 0..=grid.nz {
        for j in 0..grid.ny {
            for i in 0..=grid.nx {
                let cells = [
                    (i as isize - 1, j as isize, k as isize - 1),
                    (i as isize, j as isize, k as isize - 1),
                    (i as isize - 1, j as isize, k as isize),
                    (i as isize, j as isize, k as isize),
                ];
                changed |= resolve_diagonal_pair(grid, bvh, cells, [0, 3], [1, 2]);
            }
        }
    }
    // Edges parallel to X.
    for k in 0..=grid.nz {
        for j in 0..=grid.ny {
            for i in 0..grid.nx {
                let cells = [
                    (i as isize, j as isize - 1, k as isize - 1),
                    (i as isize, j as isize, k as isize - 1),
                    (i as isize, j as isize - 1, k as isize),
                    (i as isize, j as isize, k as isize),
                ];
                changed |= resolve_diagonal_pair(grid, bvh, cells, [0, 3], [1, 2]);
            }
        }
    }
    changed
}

fn resolve_diagonal_pair(
    grid: &mut VoxelGrid,
    bvh: &TriBvh,
    cells: [(isize, isize, isize); 4],
    diag_a: [usize; 2],
    diag_b: [usize; 2],
) -> bool {
    let flags = [
        grid.get(cells[0].0, cells[0].1, cells[0].2),
        grid.get(cells[1].0, cells[1].1, cells[1].2),
        grid.get(cells[2].0, cells[2].1, cells[2].2),
        grid.get(cells[3].0, cells[3].1, cells[3].2),
    ];
    let a_on = flags[diag_a[0]] && flags[diag_a[1]] && !flags[diag_b[0]] && !flags[diag_b[1]];
    let b_on = flags[diag_b[0]] && flags[diag_b[1]] && !flags[diag_a[0]] && !flags[diag_a[1]];
    if !a_on && !b_on {
        return false;
    }
    let kept = if a_on { diag_a } else { diag_b };
    let empty = if a_on { diag_b } else { diag_a };
    let h = grid.h();

    let mut fill: Option<(usize, f64)> = None;
    for &e in &empty {
        if let Some(sd) = cell_signed(grid, bvh, cells[e]) {
            if sd < 0.20 * h && fill.map(|(_, best)| sd < best).unwrap_or(true) {
                fill = Some((e, sd));
            }
        }
    }
    if let Some((e, _)) = fill {
        return set_cell(grid, cells[e], true);
    }

    let mut worst: Option<(usize, f64)> = None;
    for &k in &kept {
        if let Some(sd) = cell_signed(grid, bvh, cells[k]) {
            if worst.map(|(_, best)| sd > best).unwrap_or(true) {
                worst = Some((k, sd));
            }
        }
    }
    if let Some((k, _)) = worst {
        return set_cell(grid, cells[k], false);
    }
    false
}

fn repair_pinched_vertices(grid: &mut VoxelGrid, bvh: &TriBvh) -> bool {
    let mut changed = false;
    for k in 0..=grid.nz {
        for j in 0..=grid.ny {
            for i in 0..=grid.nx {
                let mut cells = Vec::new();
                for dk in [-1isize, 0] {
                    for dj in [-1isize, 0] {
                        for di in [-1isize, 0] {
                            let c = (i as isize + di, j as isize + dj, k as isize + dk);
                            if grid.get(c.0, c.1, c.2) {
                                cells.push(c);
                            }
                        }
                    }
                }
                if cells.len() < 2 {
                    continue;
                }
                let comps = face_components(&cells);
                if comps.len() < 2 {
                    continue;
                }
                if bridge_or_separate(grid, bvh, i, j, k, &cells, &comps) {
                    changed = true;
                }
            }
        }
    }
    changed
}

fn face_components(cells: &[(isize, isize, isize)]) -> Vec<Vec<usize>> {
    let n = cells.len();
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(parent: &mut [usize], mut x: usize) -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    }
    for a in 0..n {
        for b in a + 1..n {
            let d = (
                (cells[a].0 - cells[b].0).abs(),
                (cells[a].1 - cells[b].1).abs(),
                (cells[a].2 - cells[b].2).abs(),
            );
            if d.0 + d.1 + d.2 == 1 {
                let pa = find(&mut parent, a);
                let pb = find(&mut parent, b);
                parent[pa] = pb;
            }
        }
    }
    let mut groups: HashMap<usize, Vec<usize>> = HashMap::new();
    for a in 0..n {
        groups.entry(find(&mut parent, a)).or_default().push(a);
    }
    groups.into_values().collect()
}

fn bridge_or_separate(
    grid: &mut VoxelGrid,
    bvh: &TriBvh,
    i: usize,
    j: usize,
    k: usize,
    cells: &[(isize, isize, isize)],
    comps: &[Vec<usize>],
) -> bool {
    let h = grid.h();
    let mut best_fill: Option<((isize, isize, isize), f64)> = None;
    for dk in [-1isize, 0] {
        for dj in [-1isize, 0] {
            for di in [-1isize, 0] {
                let c = (i as isize + di, j as isize + dj, k as isize + dk);
                if grid.get(c.0, c.1, c.2) {
                    continue;
                }
                let Some(sd) = cell_signed(grid, bvh, c) else {
                    continue;
                };
                if sd >= 0.20 * h {
                    continue;
                }
                let touches = comps
                    .iter()
                    .filter(|comp| {
                        comp.iter().any(|&idx| {
                            let o = cells[idx];
                            (o.0 - c.0).abs() + (o.1 - c.1).abs() + (o.2 - c.2).abs() == 1
                        })
                    })
                    .count();
                if touches >= 2 && best_fill.map(|(_, best)| sd < best).unwrap_or(true) {
                    best_fill = Some((c, sd));
                }
            }
        }
    }
    if let Some((c, _)) = best_fill {
        return set_cell(grid, c, true);
    }

    // Separate the weaker component by dropping its most exterior cell.
    let mut weakest: Option<(usize, f64, usize)> = None;
    for (ci, comp) in comps.iter().enumerate() {
        let mut local: Option<(usize, f64)> = None;
        for &idx in comp {
            if let Some(sd) = cell_signed(grid, bvh, cells[idx]) {
                if local.map(|(_, best)| sd > best).unwrap_or(true) {
                    local = Some((idx, sd));
                }
            }
        }
        if let Some((idx, sd)) = local {
            if weakest
                .map(|(_, best_sd, best_len)| sd > best_sd || (sd == best_sd && comp.len() < best_len))
                .unwrap_or(true)
            {
                weakest = Some((idx, sd, comp.len()));
            }
        }
        let _ = ci;
    }
    if let Some((idx, _, _)) = weakest {
        return set_cell(grid, cells[idx], false);
    }
    false
}

fn cell_signed(grid: &VoxelGrid, bvh: &TriBvh, c: (isize, isize, isize)) -> Option<f64> {
    if c.0 < 0 || c.1 < 0 || c.2 < 0 {
        return None;
    }
    let (i, j, k) = (c.0 as usize, c.1 as usize, c.2 as usize);
    if i >= grid.nx || j >= grid.ny || k >= grid.nz {
        return None;
    }
    Some(bvh.signed_distance(grid.centroid(i, j, k)))
}

fn set_cell(grid: &mut VoxelGrid, c: (isize, isize, isize), value: bool) -> bool {
    if c.0 < 0 || c.1 < 0 || c.2 < 0 {
        return false;
    }
    let (i, j, k) = (c.0 as usize, c.1 as usize, c.2 as usize);
    if i >= grid.nx || j >= grid.ny || k >= grid.nz {
        return false;
    }
    if grid.inside[grid.idx(i, j, k)] == value {
        return false;
    }
    grid.set(i, j, k, value);
    true
}

fn pillow_boundary(nodes: &mut Vec<Vec3>, hexes: &mut Vec<[u32; 8]>, h: f64) {
    let faces = boundary_quads(hexes);
    if faces.is_empty() {
        return;
    }
    let mut incident: Vec<Vec<Vec3>> = vec![Vec::new(); nodes.len()];
    for f in &faces {
        let n = quad_normal(nodes, f);
        for &id in f {
            incident[id as usize].push(n);
        }
    }
    let mut inward = vec![Vec3::ZERO; nodes.len()];
    for i in 0..nodes.len() {
        if !incident[i].is_empty() {
            inward[i] = pillow_direction(&incident[i]);
        }
    }

    let mut inner = vec![u32::MAX; nodes.len()];
    let base_nodes = nodes.clone();
    for i in 0..base_nodes.len() {
        if inward[i].norm() < 1e-12 {
            continue;
        }
        inner[i] = nodes.len() as u32;
        nodes.push(base_nodes[i] + inward[i] * (0.24 * h));
    }

    let saved_hexes = hexes.clone();
    for scale in [1.0, 0.7, 0.45, 0.28] {
        for i in 0..base_nodes.len() {
            if inner[i] == u32::MAX {
                continue;
            }
            nodes[inner[i] as usize] = base_nodes[i] + inward[i] * (0.24 * h * scale);
        }
        for (dst, src) in hexes.iter_mut().zip(saved_hexes.iter()) {
            *dst = *src;
            for slot in dst.iter_mut() {
                let id = *slot as usize;
                if inner[id] != u32::MAX {
                    *slot = inner[id];
                }
            }
        }
        let mut extra = Vec::new();
        let mut ok = hexes.iter().all(|hx| hex_is_valid(nodes, hx));
        if ok {
            for f in &faces {
                let inner_face = [
                    inner[f[0] as usize],
                    inner[f[1] as usize],
                    inner[f[2] as usize],
                    inner[f[3] as usize],
                ];
                if inner_face.contains(&u32::MAX) {
                    ok = false;
                    break;
                }
                match orient_pillow(nodes, *f, inner_face) {
                    Some(hx) if hex_is_valid(nodes, &hx) => extra.push(hx),
                    _ => {
                        ok = false;
                        break;
                    }
                }
            }
        }
        if ok {
            hexes.extend(extra);
            return;
        }
    }
    nodes.truncate(base_nodes.len());
    nodes.clone_from(&base_nodes);
    hexes.clone_from(&saved_hexes);
}

fn pillow_direction(normals: &[Vec3]) -> Vec3 {
    let mut dir = Vec3::ZERO;
    for n in normals {
        dir -= *n;
    }
    if dir.norm() < 1e-12 {
        dir = -normals[0];
    }
    for _ in 0..5 {
        let d = dir.normalized();
        let mut adjusted = false;
        for n in normals {
            let face_in = (-*n).normalized();
            if d.dot(face_in) < 0.22 {
                dir += face_in * n.norm().max(1e-9);
                adjusted = true;
            }
        }
        if !adjusted {
            break;
        }
    }
    dir.normalized()
}

fn project_boundary(
    nodes: &mut [Vec3],
    hexes: &[[u32; 8]],
    boundary: &[bool],
    bvh: &TriBvh,
    h: f64,
) {
    let adj = hex_adjacency(nodes.len(), hexes);
    let max_move = 1.05 * h;
    for i in 0..nodes.len() {
        if !boundary[i] {
            continue;
        }
        let (q, dist, _) = bvh.closest_point(nodes[i]);
        if dist < 1e-9 || dist > max_move {
            continue;
        }
        try_move(nodes, hexes, &adj[i], i, q);
    }
}

fn smooth_hex_mesh(
    nodes: &mut [Vec3],
    hexes: &[[u32; 8]],
    boundary: &[bool],
    bvh: &TriBvh,
    iters: usize,
    snap: bool,
) {
    if iters == 0 {
        return;
    }
    let mut neigh: Vec<HashSet<u32>> = vec![HashSet::new(); nodes.len()];
    for hx in hexes {
        for face in HEX_FACES {
            for e in 0..4 {
                let a = hx[face[e]];
                let b = hx[face[(e + 1) % 4]];
                neigh[a as usize].insert(b);
                neigh[b as usize].insert(a);
            }
        }
    }
    let adj = hex_adjacency(nodes.len(), hexes);
    for _ in 0..iters {
        for i in 0..nodes.len() {
            if neigh[i].is_empty() {
                continue;
            }
            let mut acc = Vec3::ZERO;
            for &j in &neigh[i] {
                acc += nodes[j as usize];
            }
            let avg = acc / neigh[i].len() as f64;
            let target = if boundary[i] && snap {
                bvh.closest_point(nodes[i].lerp(avg, 0.35)).0
            } else if boundary[i] {
                continue;
            } else {
                nodes[i].lerp(avg, 0.55)
            };
            try_move(nodes, hexes, &adj[i], i, target);
        }
    }
}

fn improve_hex_quality(nodes: &mut [Vec3], hexes: &[[u32; 8]], boundary: &[bool]) {
    let adj = hex_adjacency(nodes.len(), hexes);
    let mut neigh: Vec<Vec<u32>> = vec![Vec::new(); nodes.len()];
    for hx in hexes {
        for &a in hx {
            for &b in hx {
                if a != b && !neigh[a as usize].contains(&b) {
                    neigh[a as usize].push(b);
                }
            }
        }
    }
    for _ in 0..5 {
        let mut worst = 1.0f64;
        for hx in hexes {
            worst = worst.min(hex_scaled_jacobian(nodes, hx));
        }
        if worst > 0.08 {
            return;
        }
        let mut moved = false;
        for i in 0..nodes.len() {
            if neigh[i].is_empty() {
                continue;
            }
            let before = incident_min_sj(nodes, hexes, &adj[i]);
            if before > 0.12 {
                continue;
            }
            let mut acc = Vec3::ZERO;
            for &j in &neigh[i] {
                acc += nodes[j as usize];
            }
            let avg = acc / neigh[i].len() as f64;
            let original = nodes[i];
            let mut best = original;
            let mut best_q = before;
            for step in [0.4, 0.22, 0.1] {
                let mut cand = original.lerp(avg, step);
                if boundary.get(i).copied().unwrap_or(false) {
                    // Boundary nodes may slide only a little so the fitted volume stays put.
                    cand = original.lerp(cand, 0.35);
                }
                nodes[i] = cand;
                let q = incident_min_sj(nodes, hexes, &adj[i]);
                if q > best_q + 1e-4 {
                    best_q = q;
                    best = cand;
                }
            }
            nodes[i] = best;
            if best_q > before + 1e-4 {
                moved = true;
            }
        }
        if !moved {
            return;
        }
    }
}

fn untangle_interior(nodes: &mut [Vec3], hexes: &[[u32; 8]], boundary: &[bool]) {
    let adj = hex_adjacency(nodes.len(), hexes);
    let mut neigh: Vec<Vec<u32>> = vec![Vec::new(); nodes.len()];
    for hx in hexes {
        for face in HEX_FACES {
            for e in 0..4 {
                let a = hx[face[e]];
                let b = hx[face[(e + 1) % 4]];
                if !neigh[a as usize].contains(&b) {
                    neigh[a as usize].push(b);
                }
                if !neigh[b as usize].contains(&a) {
                    neigh[b as usize].push(a);
                }
            }
        }
    }
    for _ in 0..8 {
        let mut improved = false;
        for i in 0..nodes.len() {
            if boundary.get(i).copied().unwrap_or(false) || neigh[i].is_empty() {
                continue;
            }
            let before = incident_min_sj(nodes, hexes, &adj[i]);
            if before > 0.18 {
                continue;
            }
            let mut acc = Vec3::ZERO;
            for &j in &neigh[i] {
                acc += nodes[j as usize];
            }
            let target = acc / neigh[i].len() as f64;
            let original = nodes[i];
            let mut best = original;
            let mut best_q = before;
            for step in [0.55, 0.3, 0.15] {
                nodes[i] = original.lerp(target, step);
                let q = incident_min_sj(nodes, hexes, &adj[i]);
                if q > best_q + 1e-4 {
                    best_q = q;
                    best = nodes[i];
                }
            }
            nodes[i] = best;
            if best_q > before + 1e-4 {
                improved = true;
            }
        }
        if !improved {
            break;
        }
    }
}

fn repair_hexes(nodes: &mut [Vec3], hexes: &[[u32; 8]]) {
    let adj = hex_adjacency(nodes.len(), hexes);
    for _ in 0..6 {
        let mut bad = Vec::new();
        for (i, hx) in hexes.iter().enumerate() {
            if !hex_is_valid(nodes, hx) {
                bad.push(i);
            }
        }
        if bad.is_empty() {
            return;
        }
        for hi in bad {
            let c = hex_centroid(nodes, &hexes[hi]);
            for &nid in &hexes[hi] {
                let i = nid as usize;
                let target = nodes[i].lerp(c, 0.12);
                try_move(nodes, hexes, &adj[i], i, target);
            }
        }
    }
}

fn try_move(nodes: &mut [Vec3], hexes: &[[u32; 8]], incident: &[usize], i: usize, target: Vec3) -> bool {
    let original = nodes[i];
    for step in [1.0, 0.75, 0.5, 0.32, 0.18, 0.08] {
        nodes[i] = original.lerp(target, step);
        if incident_min_sj(nodes, hexes, incident) > MIN_SJ {
            return true;
        }
    }
    nodes[i] = original;
    false
}

fn incident_min_sj(nodes: &[Vec3], hexes: &[[u32; 8]], incident: &[usize]) -> f64 {
    incident
        .iter()
        .map(|&hi| {
            let sj = hex_scaled_jacobian(nodes, &hexes[hi]);
            if hex_volume(nodes, &hexes[hi]) <= 0.0 {
                -sj.abs().max(1e-6)
            } else {
                sj
            }
        })
        .fold(1.0, f64::min)
}

fn hex_is_valid(nodes: &[Vec3], hx: &[u32; 8]) -> bool {
    hex_scaled_jacobian(nodes, hx) > MIN_SJ && hex_volume(nodes, hx) > 0.0
}

fn promote_to_hex20(mesh: &mut VolumeMesh, bvh: &TriBvh, snap: bool) {
    let mut edge_mid: HashMap<(u32, u32), u32> = HashMap::new();
    let boundary_faces = boundary_quads(&mesh.hexes);
    let mut boundary_edge = HashSet::new();
    for f in &boundary_faces {
        for e in 0..4 {
            let a = f[e];
            let b = f[(e + 1) % 4];
            boundary_edge.insert(if a < b { (a, b) } else { (b, a) });
        }
    }
    let mut elements = Vec::with_capacity(mesh.hexes.len());
    for hx in &mesh.hexes {
        let mut elem = hx.to_vec();
        for e in HEX20_MIDS {
            let a = hx[e[0]];
            let b = hx[e[1]];
            let key = if a < b { (a, b) } else { (b, a) };
            let mid = if let Some(&id) = edge_mid.get(&key) {
                id
            } else {
                let pa = mesh.nodes[a as usize];
                let pb = mesh.nodes[b as usize];
                let mut p = (pa + pb) * 0.5;
                if snap && boundary_edge.contains(&key) {
                    let (q, dist, _) = bvh.closest_point(p);
                    if dist < 0.45 * (pb - pa).norm() {
                        p = q;
                    }
                }
                let id = mesh.nodes.len() as u32;
                mesh.nodes.push(p);
                mesh.boundary_nodes.push(boundary_edge.contains(&key));
                edge_mid.insert(key, id);
                id
            };
            elem.push(mid);
        }
        elements.push(elem);
    }
    mesh.elements = elements;
    mesh.order = ElementOrder::Hex20;
}

pub fn hex_scaled_jacobian(nodes: &[Vec3], hx: &[u32; 8]) -> f64 {
    let p: [Vec3; 8] = std::array::from_fn(|i| nodes[hx[i] as usize]);
    hex_scaled_jacobian_pts(&p)
}

pub fn hex_scaled_jacobian_pts(p: &[Vec3; 8]) -> f64 {
    // Right-handed corner triples for Abaqus node order.
    const CORNERS: [[usize; 4]; 8] = [
        [0, 1, 3, 4],
        [1, 2, 0, 5],
        [2, 3, 1, 6],
        [3, 0, 2, 7],
        [4, 7, 5, 0],
        [5, 4, 6, 1],
        [6, 5, 7, 2],
        [7, 6, 4, 3],
    ];
    let mut m = f64::INFINITY;
    for c in CORNERS {
        let e1 = p[c[1]] - p[c[0]];
        let e2 = p[c[2]] - p[c[0]];
        let e3 = p[c[3]] - p[c[0]];
        let denom = e1.norm() * e2.norm() * e3.norm();
        let sj = if denom > 1e-18 {
            e1.dot(e2.cross(e3)) / denom
        } else {
            -1.0
        };
        m = m.min(sj);
    }
    m
}

pub fn hex_volume(nodes: &[Vec3], hx: &[u32; 8]) -> f64 {
    let p: [Vec3; 8] = std::array::from_fn(|i| nodes[hx[i] as usize]);
    hex_volume_pts(&p)
}

pub fn hex_volume_pts(p: &[Vec3; 8]) -> f64 {
    // Divergence theorem on the six boundary quads, each split into two triangles.
    let mut v = 0.0;
    for f in HEX_FACES {
        let a = p[f[0]];
        let b = p[f[1]];
        let c = p[f[2]];
        let d = p[f[3]];
        v += a.dot(b.cross(c));
        v += a.dot(c.cross(d));
    }
    v / 6.0
}

pub fn hex_mesh_volume(mesh: &VolumeMesh) -> f64 {
    mesh.hexes.iter().map(|hx| hex_volume(&mesh.nodes, hx)).sum()
}

pub fn count_inverted_hex(mesh: &VolumeMesh) -> usize {
    mesh.hexes
        .iter()
        .filter(|hx| hex_scaled_jacobian(&mesh.nodes, hx) <= 0.0 || hex_volume(&mesh.nodes, hx) <= 0.0)
        .count()
}

pub fn extract_boundary_quads(mesh: &VolumeMesh) -> Vec<[u32; 4]> {
    boundary_quads(&mesh.hexes)
}

fn quad_normal(nodes: &[Vec3], f: &[u32; 4]) -> Vec3 {
    let a = nodes[f[0] as usize];
    let b = nodes[f[1] as usize];
    let c = nodes[f[2] as usize];
    let d = nodes[f[3] as usize];
    (b - a).cross(c - a) + (c - a).cross(d - a)
}

fn orient_pillow(nodes: &[Vec3], outer: [u32; 4], inner: [u32; 4]) -> Option<[u32; 8]> {
    let candidates = [
        [outer[0], outer[1], outer[2], outer[3], inner[0], inner[1], inner[2], inner[3]],
        [outer[0], outer[3], outer[2], outer[1], inner[0], inner[3], inner[2], inner[1]],
        [inner[0], inner[1], inner[2], inner[3], outer[0], outer[1], outer[2], outer[3]],
        [inner[0], inner[3], inner[2], inner[1], outer[0], outer[3], outer[2], outer[1]],
    ];
    let mut best = None;
    let mut best_sj = 0.0;
    for hx in candidates {
        let sj = hex_scaled_jacobian(nodes, &hx);
        if sj > best_sj {
            best_sj = sj;
            best = Some(hx);
        }
    }
    best
}

fn boundary_quads(hexes: &[[u32; 8]]) -> Vec<[u32; 4]> {
    let mut faces: HashMap<[u32; 4], ([u32; 4], u32)> = HashMap::new();
    for hx in hexes {
        for f in HEX_FACES {
            let quad = [hx[f[0]], hx[f[1]], hx[f[2]], hx[f[3]]];
            let mut key = quad;
            key.sort_unstable();
            faces
                .entry(key)
                .and_modify(|e| e.1 += 1)
                .or_insert((quad, 1));
        }
    }
    faces
        .into_values()
        .filter(|(_, c)| *c == 1)
        .map(|(q, _)| q)
        .collect()
}

fn classify_hex_boundary(n: usize, hexes: &[[u32; 8]]) -> Vec<bool> {
    let mut boundary = vec![false; n];
    for q in boundary_quads(hexes) {
        for id in q {
            boundary[id as usize] = true;
        }
    }
    boundary
}

fn hex_adjacency(n: usize, hexes: &[[u32; 8]]) -> Vec<Vec<usize>> {
    let mut adj = vec![Vec::new(); n];
    for (hi, hx) in hexes.iter().enumerate() {
        for &nid in hx {
            adj[nid as usize].push(hi);
        }
    }
    adj
}

fn hex_centroid(nodes: &[Vec3], hx: &[u32; 8]) -> Vec3 {
    let mut c = Vec3::ZERO;
    for &id in hx {
        c += nodes[id as usize];
    }
    c / 8.0
}

fn compact_hex_mesh(nodes: Vec<Vec3>, hexes: Vec<[u32; 8]>) -> (Vec<Vec3>, Vec<[u32; 8]>, Vec<bool>) {
    let mut used = vec![false; nodes.len()];
    for hx in &hexes {
        for &id in hx {
            used[id as usize] = true;
        }
    }
    let mut remap = vec![u32::MAX; nodes.len()];
    let mut new_nodes = Vec::new();
    for i in 0..nodes.len() {
        if used[i] {
            remap[i] = new_nodes.len() as u32;
            new_nodes.push(nodes[i]);
        }
    }
    let mut new_hexes = hexes;
    for hx in &mut new_hexes {
        for id in hx.iter_mut() {
            *id = remap[*id as usize];
        }
    }
    let boundary = classify_hex_boundary(new_nodes.len(), &new_hexes);
    (new_nodes, new_hexes, boundary)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unit_cube_hex_metrics() {
        let nodes = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(1.0, 0.0, 1.0),
            Vec3::new(1.0, 1.0, 1.0),
            Vec3::new(0.0, 1.0, 1.0),
        ];
        let hx = [0, 1, 2, 3, 4, 5, 6, 7];
        let sj = hex_scaled_jacobian(&nodes, &hx);
        let vol = hex_volume(&nodes, &hx);
        assert!((sj - 1.0).abs() < 1e-9, "sj={sj}");
        assert!((vol - 1.0).abs() < 1e-9, "vol={vol}");
    }
}
