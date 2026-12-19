//! Volume meshing dispatch: all-hex grid projection, or BCC marching tetrahedra.

use crate::bvh::TriBvh;
use crate::math::{tet_signed_volume, Vec3};
use crate::mesh::{ElementOrder, VolumeMesh, TET10_MIDS, TET_FACES};
use crate::surface::SurfaceMesh;
use std::collections::{HashMap, HashSet};

#[derive(Clone, Debug)]
pub struct MeshParams {
    pub target_size: f64,
    pub order: ElementOrder,
    pub smoothing_iters: usize,
    pub snap_boundary: bool,
}

impl Default for MeshParams {
    fn default() -> Self {
        Self {
            target_size: 5.0,
            order: ElementOrder::Hex8,
            smoothing_iters: 4,
            snap_boundary: true,
        }
    }
}

#[derive(Clone, Debug)]
pub struct MeshBuild {
    pub mesh: VolumeMesh,
    pub effective_h: f64,
    pub cad_volume_mm3: f64,
}

pub fn generate_volume_mesh(surface: &SurfaceMesh, params: &MeshParams) -> Result<MeshBuild, String> {
    if surface.triangles.len() < 4 {
        return Err("Surface mesh has too few triangles".into());
    }
    if params.order.is_hex() {
        return crate::hexmesh::generate_hex_mesh(surface, params);
    }

    let bvh = surface.build_bvh();
    let cad_volume = surface.volume().abs();
    if cad_volume < 1e-6 {
        return Err("Surface mesh volume is degenerate".into());
    }

    let aabb = surface.aabb();
    let mut h = params.target_size.clamp(1.5, 20.0);
    h = enforce_size_cap(aabb.diagonal(), cad_volume, h);

    let (mut nodes, tets) = stuff_bcc(surface, &bvh, h)?;
    if tets.is_empty() {
        return Err("Mesher produced no tetrahedra; try a smaller element size".into());
    }

    let mut boundary = classify_boundary_nodes(nodes.len(), &tets);
    if params.snap_boundary {
        snap_boundary_nodes(&mut nodes, &boundary, &tets, &bvh, h);
        boundary = classify_boundary_nodes(nodes.len(), &tets);
    }

    laplacian_smooth(&mut nodes, &tets, &boundary, params.smoothing_iters);
    if params.snap_boundary {
        boundary_quality_smooth(&mut nodes, &tets, &boundary, &bvh, params.smoothing_iters.max(2));
    }
    repair_inversions(&mut nodes, &tets);
    let (mut nodes, tets) = collapse_slivers(nodes, tets, &bvh, h);
    let boundary = classify_boundary_nodes(nodes.len(), &tets);
    repair_inversions(&mut nodes, &tets);

    let (nodes, tets, boundary) = compact_mesh(nodes, tets, boundary);
    if tets.is_empty() {
        return Err("All tetrahedra were discarded during cleanup".into());
    }

    let mut mesh = VolumeMesh {
        nodes,
        tets,
        hexes: Vec::new(),
        elements: Vec::new(),
        order: params.order,
        boundary_nodes: boundary,
    };
    if params.order == ElementOrder::Tet10 {
        promote_to_tet10(&mut mesh, &bvh, params.snap_boundary);
    } else {
        mesh.elements = mesh.tets.iter().map(|t| t.to_vec()).collect();
    }

    let inverted = count_inverted(&mesh);
    if inverted > 0 {
        return Err(format!(
            "Mesher produced {inverted} inverted elements after repair"
        ));
    }

    Ok(MeshBuild {
        mesh,
        effective_h: h,
        cad_volume_mm3: cad_volume,
    })
}

fn enforce_size_cap(diag: f64, volume: f64, mut h: f64) -> f64 {
    // Keep browser jobs bounded: ~180k tets / 90k nodes.
    const MAX_TETS: f64 = 180_000.0;
    loop {
        let est = (volume / (0.12 * h * h * h)).max(1.0);
        let lattice = (diag / h).powi(3) * 2.0;
        if est <= MAX_TETS && lattice <= 250_000.0 {
            break;
        }
        h *= 1.12;
        if h > 20.0 {
            break;
        }
    }
    h
}

struct Lattice {
    points: Vec<Vec3>,
    sd: Vec<f64>,
    tets: Vec<[u32; 4]>,
}

fn stuff_bcc(surface: &SurfaceMesh, bvh: &TriBvh, h: f64) -> Result<(Vec<Vec3>, Vec<[u32; 4]>), String> {
    let lattice = build_bcc(surface, bvh, h);
    if lattice.tets.is_empty() {
        return Err("BCC lattice is empty".into());
    }

    let mut nodes = lattice.points.clone();
    let mut out_tets: Vec<[u32; 4]> = Vec::new();
    let mut edge_cuts: HashMap<(u32, u32), u32> = HashMap::new();

    let snap_band = 0.14 * h;
    // Snap near-surface lattice vertices first so cuts are not microscopic.
    for i in 0..nodes.len() {
        if lattice.sd[i].abs() < snap_band {
            let (q, _, _) = bvh.closest_point(nodes[i]);
            nodes[i] = q;
        }
    }
    let mut sd = lattice.sd.clone();
    for i in 0..nodes.len() {
        if lattice.sd[i].abs() < snap_band {
            sd[i] = 0.0;
        } else {
            // Recompute sign from the possibly unchanged position.
            sd[i] = if bvh.contains(nodes[i]) {
                -lattice.sd[i].abs().max(1e-9)
            } else {
                lattice.sd[i].abs().max(1e-9)
            };
        }
    }

    for tet in &lattice.tets {
        marching_tet(*tet, &sd, &mut out_tets, &mut edge_cuts, &mut nodes);
    }

    // Drop unused lattice vertices later via compact.
    let mut kept = Vec::with_capacity(out_tets.len());
    for mut t in out_tets {
        let v = tet_signed_volume(
            nodes[t[0] as usize],
            nodes[t[1] as usize],
            nodes[t[2] as usize],
            nodes[t[3] as usize],
        );
        if v.abs() < 1e-10 {
            continue;
        }
        if v < 0.0 {
            t.swap(2, 3);
        }
        kept.push(t);
    }
    Ok((nodes, kept))
}

fn build_bcc(surface: &SurfaceMesh, bvh: &TriBvh, h: f64) -> Lattice {
    let pad = 2.0 * h;
    let bb = surface.aabb().pad(pad);
    let origin = bb.min;
    let ext = bb.extent();
    let nx = ((ext.x / h).ceil() as i32).max(2);
    let ny = ((ext.y / h).ceil() as i32).max(2);
    let nz = ((ext.z / h).ceil() as i32).max(2);

    let mut points = Vec::new();
    let mut primary = HashMap::<(i32, i32, i32), u32>::new();
    let mut body = HashMap::<(i32, i32, i32), u32>::new();

    for k in 0..=nz {
        for j in 0..=ny {
            for i in 0..=nx {
                let p = Vec3::new(
                    origin.x + i as f64 * h,
                    origin.y + j as f64 * h,
                    origin.z + k as f64 * h,
                );
                let id = points.len() as u32;
                points.push(p);
                primary.insert((i, j, k), id);
            }
        }
    }
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                let p = Vec3::new(
                    origin.x + (i as f64 + 0.5) * h,
                    origin.y + (j as f64 + 0.5) * h,
                    origin.z + (k as f64 + 0.5) * h,
                );
                let id = points.len() as u32;
                points.push(p);
                body.insert((i, j, k), id);
            }
        }
    }

    let mut tets = Vec::new();
    // Faces perpendicular to X.
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx - 1 {
                let c0 = body[&(i, j, k)];
                let c1 = body[&(i + 1, j, k)];
                let corners = [
                    primary[&(i + 1, j, k)],
                    primary[&(i + 1, j + 1, k)],
                    primary[&(i + 1, j + 1, k + 1)],
                    primary[&(i + 1, j, k + 1)],
                ];
                push_face_tets(&mut tets, corners, c0, c1);
            }
        }
    }
    // Faces perpendicular to Y.
    for k in 0..nz {
        for j in 0..ny - 1 {
            for i in 0..nx {
                let c0 = body[&(i, j, k)];
                let c1 = body[&(i, j + 1, k)];
                let corners = [
                    primary[&(i, j + 1, k)],
                    primary[&(i + 1, j + 1, k)],
                    primary[&(i + 1, j + 1, k + 1)],
                    primary[&(i, j + 1, k + 1)],
                ];
                push_face_tets(&mut tets, corners, c0, c1);
            }
        }
    }
    // Faces perpendicular to Z.
    for k in 0..nz - 1 {
        for j in 0..ny {
            for i in 0..nx {
                let c0 = body[&(i, j, k)];
                let c1 = body[&(i, j, k + 1)];
                let corners = [
                    primary[&(i, j, k + 1)],
                    primary[&(i + 1, j, k + 1)],
                    primary[&(i + 1, j + 1, k + 1)],
                    primary[&(i, j + 1, k + 1)],
                ];
                push_face_tets(&mut tets, corners, c0, c1);
            }
        }
    }

    let mut sd = vec![0.0; points.len()];
    for (i, p) in points.iter().enumerate() {
        sd[i] = signed_distance_fast(bvh, *p);
    }

    Lattice { points, sd, tets }
}

fn signed_distance_fast(bvh: &TriBvh, p: Vec3) -> f64 {
    let dist = bvh.unsigned_distance(p);
    if dist < 1e-12 {
        0.0
    } else if bvh.contains(p) {
        -dist
    } else {
        dist
    }
}

fn push_face_tets(tets: &mut Vec<[u32; 4]>, corners: [u32; 4], c0: u32, c1: u32) {
    for e in 0..4 {
        let a = corners[e];
        let b = corners[(e + 1) % 4];
        tets.push([a, b, c0, c1]);
    }
}

fn marching_tet(
    tet: [u32; 4],
    sd: &[f64],
    out: &mut Vec<[u32; 4]>,
    cuts: &mut HashMap<(u32, u32), u32>,
    all_nodes: &mut Vec<Vec3>,
) {
    let mut keep = [false; 4];
    let mut n_keep = 0;
    for i in 0..4 {
        keep[i] = sd[tet[i] as usize] <= 0.0;
        if keep[i] {
            n_keep += 1;
        }
    }
    if n_keep == 0 {
        return;
    }
    if n_keep == 4 {
        push_unique(out, tet);
        return;
    }

    let cut = |a: u32, b: u32, cuts: &mut HashMap<(u32, u32), u32>, all_nodes: &mut Vec<Vec3>| {
        let key = if a < b { (a, b) } else { (b, a) };
        if let Some(&id) = cuts.get(&key) {
            return id;
        }
        let da = sd[a as usize];
        let db = sd[b as usize];
        // A vertex already on the surface is the cut; do not invent a tiny edge.
        if da.abs() <= 1e-12 {
            cuts.insert(key, a);
            return a;
        }
        if db.abs() <= 1e-12 {
            cuts.insert(key, b);
            return b;
        }
        let t = if (da - db).abs() < 1e-18 {
            0.5
        } else {
            (da / (da - db)).clamp(0.0, 1.0)
        };
        if t <= 1e-8 {
            cuts.insert(key, a);
            return a;
        }
        if t >= 1.0 - 1e-8 {
            cuts.insert(key, b);
            return b;
        }
        let p = all_nodes[a as usize].lerp(all_nodes[b as usize], t);
        let id = all_nodes.len() as u32;
        all_nodes.push(p);
        cuts.insert(key, id);
        id
    };

    if n_keep == 1 {
        let mut lone = 0;
        for (i, kept) in keep.iter().enumerate() {
            if *kept {
                lone = i;
                break;
            }
        }
        let a = tet[lone];
        let others: Vec<u32> = (0..4).filter(|&i| i != lone).map(|i| tet[i]).collect();
        let p = cut(a, others[0], cuts, all_nodes);
        let q = cut(a, others[1], cuts, all_nodes);
        let r = cut(a, others[2], cuts, all_nodes);
        push_unique(out, [a, p, q, r]);
        return;
    }

    if n_keep == 3 {
        let mut outside = 0;
        for (i, kept) in keep.iter().enumerate() {
            if !*kept {
                outside = i;
                break;
            }
        }
        let d = tet[outside];
        let kept: Vec<u32> = (0..4).filter(|&i| i != outside).map(|i| tet[i]).collect();
        let a = kept[0];
        let b = kept[1];
        let c = kept[2];
        let p = cut(d, a, cuts, all_nodes);
        let q = cut(d, b, cuts, all_nodes);
        let r = cut(d, c, cuts, all_nodes);
        // Prism (a,b,c,p,q,r) split into 3 tets.
        push_unique(out, [a, b, c, r]);
        push_unique(out, [a, b, r, q]);
        push_unique(out, [a, q, r, p]);
        return;
    }

    // n_keep == 2
    let mut inn = [0u32; 2];
    let mut outv = [0u32; 2];
    let mut ni = 0;
    let mut no = 0;
    for i in 0..4 {
        if keep[i] {
            inn[ni] = tet[i];
            ni += 1;
        } else {
            outv[no] = tet[i];
            no += 1;
        }
    }
    let a = inn[0];
    let b = inn[1];
    let c = outv[0];
    let d = outv[1];
    let pac = cut(a, c, cuts, all_nodes);
    let pad = cut(a, d, cuts, all_nodes);
    let pbc = cut(b, c, cuts, all_nodes);
    let pbd = cut(b, d, cuts, all_nodes);
    push_unique(out, [a, b, pbc, pbd]);
    push_unique(out, [a, pbc, pac, pbd]);
    push_unique(out, [a, pac, pad, pbd]);
}

fn push_unique(out: &mut Vec<[u32; 4]>, t: [u32; 4]) {
    if t[0] == t[1] || t[0] == t[2] || t[0] == t[3] || t[1] == t[2] || t[1] == t[3] || t[2] == t[3]
    {
        return;
    }
    out.push(t);
}

fn classify_boundary_nodes(n: usize, tets: &[[u32; 4]]) -> Vec<bool> {
    let mut face_count: HashMap<(u32, u32, u32), u32> = HashMap::new();
    for t in tets {
        for f in TET_FACES {
            let mut ids = [t[f[0]], t[f[1]], t[f[2]]];
            ids.sort_unstable();
            *face_count.entry((ids[0], ids[1], ids[2])).or_insert(0) += 1;
        }
    }
    let mut boundary = vec![false; n];
    for (face, count) in face_count {
        if count == 1 {
            boundary[face.0 as usize] = true;
            boundary[face.1 as usize] = true;
            boundary[face.2 as usize] = true;
        }
    }
    boundary
}

fn snap_boundary_nodes(
    nodes: &mut [Vec3],
    boundary: &[bool],
    tets: &[[u32; 4]],
    bvh: &TriBvh,
    h: f64,
) {
    let adj = node_tet_adjacency(nodes.len(), tets);
    let max_move = 0.55 * h;
    for i in 0..nodes.len() {
        if !boundary[i] {
            continue;
        }
        let (q, dist, _) = bvh.closest_point(nodes[i]);
        if dist < 1e-9 || dist > max_move {
            continue;
        }
        let original = nodes[i];
        let mut step = 1.0;
        let mut accepted = false;
        for _ in 0..6 {
            nodes[i] = original.lerp(q, step);
            if incident_positive(nodes, tets, &adj[i]) {
                accepted = true;
                break;
            }
            step *= 0.5;
        }
        if !accepted {
            nodes[i] = original;
        }
    }
}

fn laplacian_smooth(nodes: &mut [Vec3], tets: &[[u32; 4]], boundary: &[bool], iters: usize) {
    if iters == 0 {
        return;
    }
    let mut neigh: Vec<HashSet<u32>> = vec![HashSet::new(); nodes.len()];
    for t in tets {
        for i in 0..4 {
            for j in 0..4 {
                if i != j {
                    neigh[t[i] as usize].insert(t[j]);
                }
            }
        }
    }
    let adj = node_tet_adjacency(nodes.len(), tets);
    for _ in 0..iters {
        let mut next = nodes.to_vec();
        for i in 0..nodes.len() {
            if boundary[i] || neigh[i].is_empty() {
                continue;
            }
            let mut acc = Vec3::ZERO;
            for &j in &neigh[i] {
                acc += nodes[j as usize];
            }
            let avg = acc / neigh[i].len() as f64;
            let original = nodes[i];
            let mut step = 0.65;
            let mut placed = original;
            for _ in 0..5 {
                let cand = original.lerp(avg, step);
                next[i] = cand;
                // Check against already-updated neighbors? Use mixed field.
                let mut tmp = nodes.to_vec();
                tmp[i] = cand;
                if incident_positive(&tmp, tets, &adj[i]) {
                    placed = cand;
                    break;
                }
                step *= 0.5;
            }
            next[i] = placed;
        }
        nodes.copy_from_slice(&next);
    }
}

fn boundary_quality_smooth(
    nodes: &mut [Vec3],
    tets: &[[u32; 4]],
    boundary: &[bool],
    bvh: &TriBvh,
    iters: usize,
) {
    let mut neigh: Vec<Vec<u32>> = vec![Vec::new(); nodes.len()];
    for t in tets {
        for i in 0..4 {
            for j in 0..4 {
                if i != j && !neigh[t[i] as usize].contains(&t[j]) {
                    neigh[t[i] as usize].push(t[j]);
                }
            }
        }
    }
    let adj = node_tet_adjacency(nodes.len(), tets);
    for _ in 0..iters {
        for i in 0..nodes.len() {
            if !boundary[i] || neigh[i].is_empty() {
                continue;
            }
            let before = min_incident_quality(nodes, tets, &adj[i]);
            if before > 0.28 {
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
            for step in [0.45, 0.25, 0.12] {
                let cand = bvh.closest_point(original.lerp(avg, step)).0;
                nodes[i] = cand;
                if incident_positive(nodes, tets, &adj[i]) {
                    let q = min_incident_quality(nodes, tets, &adj[i]);
                    if q > best_q + 1e-4 {
                        best_q = q;
                        best = cand;
                    }
                }
            }
            nodes[i] = best;
        }
    }
}

fn min_incident_quality(nodes: &[Vec3], tets: &[[u32; 4]], incident: &[usize]) -> f64 {
    let mut q: f64 = 1.0;
    for &ti in incident {
        let t = tets[ti];
        let eq = crate::quality::element_quality(
            nodes[t[0] as usize],
            nodes[t[1] as usize],
            nodes[t[2] as usize],
            nodes[t[3] as usize],
        );
        q = q.min(eq.radius_ratio);
    }
    q
}

fn collapse_slivers(
    mut nodes: Vec<Vec3>,
    mut tets: Vec<[u32; 4]>,
    bvh: &TriBvh,
    h: f64,
) -> (Vec<Vec3>, Vec<[u32; 4]>) {
    let vol_eps = 1e-4 * h * h * h;
    let mut skipped = std::collections::HashSet::<[u32; 4]>::new();
    for _ in 0..120 {
        let mut worst: Option<(f64, usize, [u32; 4])> = None;
        for (i, t) in tets.iter().enumerate() {
            let mut key = *t;
            key.sort_unstable();
            if skipped.contains(&key) {
                continue;
            }
            let q = crate::quality::element_quality(
                nodes[t[0] as usize],
                nodes[t[1] as usize],
                nodes[t[2] as usize],
                nodes[t[3] as usize],
            );
            if (q.radius_ratio < 0.025 || q.volume < vol_eps)
                && worst.map(|(wq, _, _)| q.radius_ratio < wq).unwrap_or(true)
            {
                worst = Some((q.radius_ratio, i, key));
            }
        }
        let Some((_, ti, key)) = worst else { break };
        if !try_collapse_tet(&mut nodes, &mut tets, ti, bvh) {
            skipped.insert(key);
        }
    }
    (nodes, tets)
}

fn try_collapse_tet(
    nodes: &mut Vec<Vec3>,
    tets: &mut Vec<[u32; 4]>,
    ti: usize,
    bvh: &TriBvh,
) -> bool {
    let t = tets[ti];
    let mut edges = [
        (t[0], t[1]),
        (t[0], t[2]),
        (t[0], t[3]),
        (t[1], t[2]),
        (t[1], t[3]),
        (t[2], t[3]),
    ];
    edges.sort_by(|a, b| {
        let la = (nodes[a.0 as usize] - nodes[a.1 as usize]).norm();
        let lb = (nodes[b.0 as usize] - nodes[b.1 as usize]).norm();
        la.partial_cmp(&lb).unwrap()
    });
    let boundary = classify_boundary_nodes(nodes.len(), tets);
    for (u, v) in edges {
        let saved_nodes = nodes.clone();
        let saved_tets = tets.clone();
        let mut target = (nodes[u as usize] + nodes[v as usize]) * 0.5;
        let ub = boundary[u as usize];
        let vb = boundary[v as usize];
        if ub || vb {
            target = bvh.closest_point(target).0;
        }
        nodes[u as usize] = target;
        for tet in tets.iter_mut() {
            for n in tet.iter_mut() {
                if *n == v {
                    *n = u;
                }
            }
        }
        tets.retain(|tet| {
            tet[0] != tet[1] && tet[0] != tet[2] && tet[0] != tet[3] && tet[1] != tet[2] && tet[1] != tet[3] && tet[2] != tet[3]
        });
        let mut ok = !tets.is_empty();
        if ok {
            for tet in tets.iter() {
                let vol = tet_signed_volume(
                    nodes[tet[0] as usize],
                    nodes[tet[1] as usize],
                    nodes[tet[2] as usize],
                    nodes[tet[3] as usize],
                );
                if vol <= 1e-12 {
                    ok = false;
                    break;
                }
            }
        }
        if ok {
            return true;
        }
        *nodes = saved_nodes;
        *tets = saved_tets;
    }
    false
}

fn repair_inversions(nodes: &mut [Vec3], tets: &[[u32; 4]]) {
    let adj = node_tet_adjacency(nodes.len(), tets);
    for _ in 0..8 {
        let mut bad = Vec::new();
        for (ti, t) in tets.iter().enumerate() {
            let v = tet_signed_volume(
                nodes[t[0] as usize],
                nodes[t[1] as usize],
                nodes[t[2] as usize],
                nodes[t[3] as usize],
            );
            if v <= 1e-12 {
                bad.push(ti);
            }
        }
        if bad.is_empty() {
            return;
        }
        for ti in bad {
            let t = tets[ti];
            // Pull vertices toward the tet centroid of the other three? Better:
            // move each vertex a little toward the average of its neighbors' previous positions.
            let c = (nodes[t[0] as usize]
                + nodes[t[1] as usize]
                + nodes[t[2] as usize]
                + nodes[t[3] as usize])
                / 4.0;
            for &nid in &t {
                let i = nid as usize;
                let original = nodes[i];
                nodes[i] = original.lerp(c, 0.15);
                if !incident_positive(nodes, tets, &adj[i]) {
                    nodes[i] = original;
                }
            }
        }
    }
}

fn node_tet_adjacency(n: usize, tets: &[[u32; 4]]) -> Vec<Vec<usize>> {
    let mut adj = vec![Vec::new(); n];
    for (ti, t) in tets.iter().enumerate() {
        for &nid in t {
            adj[nid as usize].push(ti);
        }
    }
    adj
}

fn incident_positive(nodes: &[Vec3], tets: &[[u32; 4]], incident: &[usize]) -> bool {
    for &ti in incident {
        let t = tets[ti];
        let v = tet_signed_volume(
            nodes[t[0] as usize],
            nodes[t[1] as usize],
            nodes[t[2] as usize],
            nodes[t[3] as usize],
        );
        if v <= 1e-14 {
            return false;
        }
    }
    true
}

fn compact_mesh(
    nodes: Vec<Vec3>,
    tets: Vec<[u32; 4]>,
    boundary: Vec<bool>,
) -> (Vec<Vec3>, Vec<[u32; 4]>, Vec<bool>) {
    let mut used = vec![false; nodes.len()];
    let mut kept_tets = Vec::new();
    for t in tets {
        let v = tet_signed_volume(
            nodes[t[0] as usize],
            nodes[t[1] as usize],
            nodes[t[2] as usize],
            nodes[t[3] as usize],
        );
        if v > 1e-12 {
            used[t[0] as usize] = true;
            used[t[1] as usize] = true;
            used[t[2] as usize] = true;
            used[t[3] as usize] = true;
            kept_tets.push(t);
        }
    }
    let mut remap = vec![u32::MAX; nodes.len()];
    let mut new_nodes = Vec::new();
    let mut new_boundary = Vec::new();
    for i in 0..nodes.len() {
        if used[i] {
            remap[i] = new_nodes.len() as u32;
            new_nodes.push(nodes[i]);
            new_boundary.push(boundary.get(i).copied().unwrap_or(false));
        }
    }
    for t in &mut kept_tets {
        t[0] = remap[t[0] as usize];
        t[1] = remap[t[1] as usize];
        t[2] = remap[t[2] as usize];
        t[3] = remap[t[3] as usize];
    }
    (new_nodes, kept_tets, new_boundary)
}

fn promote_to_tet10(mesh: &mut VolumeMesh, bvh: &TriBvh, snap: bool) {
    let mut edge_mid: HashMap<(u32, u32), u32> = HashMap::new();
    let mut boundary_edge: HashSet<(u32, u32)> = HashSet::new();
    let mut face_count: HashMap<(u32, u32, u32), u32> = HashMap::new();
    for t in &mesh.tets {
        for f in TET_FACES {
            let mut ids = [t[f[0]], t[f[1]], t[f[2]]];
            ids.sort_unstable();
            *face_count.entry((ids[0], ids[1], ids[2])).or_insert(0) += 1;
        }
    }
    for (face, count) in &face_count {
        if *count == 1 {
            for (a, b) in [(face.0, face.1), (face.1, face.2), (face.2, face.0)] {
                let key = if a < b { (a, b) } else { (b, a) };
                boundary_edge.insert(key);
            }
        }
    }

    let mut elements = Vec::with_capacity(mesh.tets.len());
    for t in &mesh.tets {
        let mut elem = vec![t[0], t[1], t[2], t[3]];
        for e in TET10_MIDS {
            let a = t[e[0]];
            let b = t[e[1]];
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
                mesh.boundary_nodes
                    .push(boundary_edge.contains(&key));
                edge_mid.insert(key, id);
                id
            };
            elem.push(mid);
        }
        elements.push(elem);
    }

    // If any quadratic element looks inverted at corners, revert its unique mid-edge
    // nodes that we can safely reset. Shared mids: reset the whole edge if needed.
    let mut reset_edges = HashSet::new();
    for (ei, elem) in elements.iter().enumerate() {
        if !tet10_positive(&mesh.nodes, elem) {
            let t = mesh.tets[ei];
            for e in TET10_MIDS {
                let a = t[e[0]];
                let b = t[e[1]];
                let key = if a < b { (a, b) } else { (b, a) };
                reset_edges.insert(key);
            }
        }
    }
    for key in reset_edges {
        if let Some(&id) = edge_mid.get(&key) {
            let pa = mesh.nodes[key.0 as usize];
            let pb = mesh.nodes[key.1 as usize];
            mesh.nodes[id as usize] = (pa + pb) * 0.5;
        }
    }

    mesh.elements = elements;
    mesh.order = ElementOrder::Tet10;
}

fn tet10_positive(nodes: &[Vec3], elem: &[u32]) -> bool {
    // Sample the quadratic map Jacobian at the four corners and the centroid.
    let p: Vec<Vec3> = elem.iter().map(|&i| nodes[i as usize]).collect();
    let samples = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
        [0.25, 0.25, 0.25, 0.25],
    ];
    for s in samples {
        if quadratic_jacobian(&p, s) <= 1e-12 {
            return false;
        }
    }
    true
}

fn quadratic_jacobian(p: &[Vec3], l: [f64; 4]) -> f64 {
    // Derivatives of TET10 shape functions wrt barycentric L1,L2,L3 (L4 = 1-L1-L2-L3).
    let (l1, l2, l3, l4) = (l[0], l[1], l[2], l[3]);
    // dN/dL1, dN/dL2, dN/dL3
    let dn_dl1 = [
        4.0 * l1 - 1.0,
        0.0,
        0.0,
        -(4.0 * l4 - 1.0),
        4.0 * l2,
        0.0,
        4.0 * l3,
        4.0 * (l4 - l1),
        -4.0 * l2,
        -4.0 * l3,
    ];
    let dn_dl2 = [
        0.0,
        4.0 * l2 - 1.0,
        0.0,
        -(4.0 * l4 - 1.0),
        4.0 * l1,
        4.0 * l3,
        0.0,
        -4.0 * l1,
        4.0 * (l4 - l2),
        -4.0 * l3,
    ];
    let dn_dl3 = [
        0.0,
        0.0,
        4.0 * l3 - 1.0,
        -(4.0 * l4 - 1.0),
        0.0,
        4.0 * l2,
        4.0 * l1,
        -4.0 * l1,
        -4.0 * l2,
        4.0 * (l4 - l3),
    ];
    let mut d1 = Vec3::ZERO;
    let mut d2 = Vec3::ZERO;
    let mut d3 = Vec3::ZERO;
    for i in 0..10 {
        d1 += p[i] * dn_dl1[i];
        d2 += p[i] * dn_dl2[i];
        d3 += p[i] * dn_dl3[i];
    }
    d1.dot(d2.cross(d3))
}

pub fn count_inverted(mesh: &VolumeMesh) -> usize {
    if mesh.order.is_hex() {
        return crate::hexmesh::count_inverted_hex(mesh);
    }
    mesh.tets
        .iter()
        .filter(|t| {
            tet_signed_volume(
                mesh.nodes[t[0] as usize],
                mesh.nodes[t[1] as usize],
                mesh.nodes[t[2] as usize],
                mesh.nodes[t[3] as usize],
            ) <= 0.0
        })
        .count()
}

pub fn mesh_volume(mesh: &VolumeMesh) -> f64 {
    if mesh.order.is_hex() {
        return crate::hexmesh::hex_mesh_volume(mesh);
    }
    mesh.tets
        .iter()
        .map(|t| {
            tet_signed_volume(
                mesh.nodes[t[0] as usize],
                mesh.nodes[t[1] as usize],
                mesh.nodes[t[2] as usize],
                mesh.nodes[t[3] as usize],
            )
        })
        .sum()
}

pub fn extract_boundary_triangles(mesh: &VolumeMesh) -> Vec<[u32; 3]> {
    let mut faces: HashMap<(u32, u32, u32), ([u32; 3], u32)> = HashMap::new();
    for t in &mesh.tets {
        let oriented = [
            [t[0], t[2], t[1]],
            [t[0], t[1], t[3]],
            [t[1], t[2], t[3]],
            [t[2], t[0], t[3]],
        ];
        for f in oriented {
            let mut key = f;
            key.sort_unstable();
            faces
                .entry((key[0], key[1], key[2]))
                .and_modify(|e| e.1 += 1)
                .or_insert((f, 1));
        }
    }
    faces
        .into_values()
        .filter(|(_, c)| *c == 1)
        .map(|(f, _)| f)
        .collect()
}
