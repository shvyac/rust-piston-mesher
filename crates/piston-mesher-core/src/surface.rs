//! Closed triangle surface mesh utilities.

use crate::bvh::TriBvh;
use crate::math::{triangle_normal, Aabb, Vec3};
use std::collections::HashMap;

#[derive(Clone, Debug)]
pub struct SurfaceMesh {
    pub vertices: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
}

impl SurfaceMesh {
    pub fn new(vertices: Vec<Vec3>, triangles: Vec<[u32; 3]>) -> Self {
        let mut m = Self {
            vertices,
            triangles,
        };
        m.weld(1e-7);
        m.remove_degenerates();
        m.make_winding_consistent();
        m.orient_outward();
        m
    }

    pub fn aabb(&self) -> Aabb {
        Aabb::from_points(&self.vertices)
    }

    pub fn volume(&self) -> f64 {
        let mut v = 0.0;
        for t in &self.triangles {
            let a = self.vertices[t[0] as usize];
            let b = self.vertices[t[1] as usize];
            let c = self.vertices[t[2] as usize];
            v += a.dot(b.cross(c));
        }
        v / 6.0
    }

    pub fn build_bvh(&self) -> TriBvh {
        TriBvh::build(&self.vertices, &self.triangles)
    }

    pub fn weld(&mut self, eps: f64) {
        let scale = 1.0 / eps.max(1e-12);
        let mut map: HashMap<(i64, i64, i64), u32> = HashMap::new();
        let mut new_verts = Vec::new();
        let mut remap = vec![0u32; self.vertices.len()];
        for (i, p) in self.vertices.iter().enumerate() {
            let key = (
                (p.x * scale).round() as i64,
                (p.y * scale).round() as i64,
                (p.z * scale).round() as i64,
            );
            let id = *map.entry(key).or_insert_with(|| {
                let id = new_verts.len() as u32;
                new_verts.push(*p);
                id
            });
            remap[i] = id;
        }
        for t in &mut self.triangles {
            t[0] = remap[t[0] as usize];
            t[1] = remap[t[1] as usize];
            t[2] = remap[t[2] as usize];
        }
        self.vertices = new_verts;
    }

    pub fn remove_degenerates(&mut self) {
        self.triangles.retain(|t| {
            if t[0] == t[1] || t[1] == t[2] || t[2] == t[0] {
                return false;
            }
            let a = self.vertices[t[0] as usize];
            let b = self.vertices[t[1] as usize];
            let c = self.vertices[t[2] as usize];
            triangle_normal(a, b, c).norm() > 1e-14
        });
    }

    pub fn orient_outward(&mut self) {
        if self.volume() < 0.0 {
            for t in &mut self.triangles {
                t.swap(1, 2);
            }
        }
    }

    /// Flip triangles so neighboring faces share opposite directed edges.
    pub fn make_winding_consistent(&mut self) {
        let n = self.triangles.len();
        if n == 0 {
            return;
        }
        let mut edge_tris: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
        for (ti, t) in self.triangles.iter().enumerate() {
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                let key = if a < b { (a, b) } else { (b, a) };
                edge_tris.entry(key).or_default().push(ti);
            }
        }
        let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
        for tris in edge_tris.values() {
            if tris.len() == 2 {
                adj[tris[0]].push(tris[1]);
                adj[tris[1]].push(tris[0]);
            }
        }
        let mut seen = vec![false; n];
        for start in 0..n {
            if seen[start] {
                continue;
            }
            let mut stack = vec![start];
            seen[start] = true;
            while let Some(ti) = stack.pop() {
                let t = self.triangles[ti];
                for &nb in &adj[ti] {
                    if seen[nb] {
                        continue;
                    }
                    if shares_same_directed_edge(t, self.triangles[nb]) {
                        self.triangles[nb].swap(1, 2);
                    }
                    seen[nb] = true;
                    stack.push(nb);
                }
            }
        }
    }

    pub fn is_closed_manifold(&self) -> bool {
        let mut edges: HashMap<(u32, u32), i32> = HashMap::new();
        for t in &self.triangles {
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                let key = if a < b { (a, b) } else { (b, a) };
                *edges.entry(key).or_insert(0) += 1;
            }
        }
        !edges.is_empty() && edges.values().all(|&c| c == 2)
    }
}

/// Extract a closed triangle mesh from a signed-distance field via marching tetrahedra.
pub fn mesh_from_sdf<F>(sdf: F, bounds: Aabb, resolution: f64) -> SurfaceMesh
where
    F: Fn(Vec3) -> f64,
{
    let ext = bounds.extent();
    let nx = ((ext.x / resolution).ceil() as usize).max(2);
    let ny = ((ext.y / resolution).ceil() as usize).max(2);
    let nz = ((ext.z / resolution).ceil() as usize).max(2);
    let dx = ext.x / nx as f64;
    let dy = ext.y / ny as f64;
    let dz = ext.z / nz as f64;

    let idx = |i: usize, j: usize, k: usize| -> usize { (k * (ny + 1) + j) * (nx + 1) + i };
    let mut values = vec![0.0; (nx + 1) * (ny + 1) * (nz + 1)];
    let mut points = vec![Vec3::ZERO; values.len()];
    for k in 0..=nz {
        for j in 0..=ny {
            for i in 0..=nx {
                let p = Vec3::new(
                    bounds.min.x + i as f64 * dx,
                    bounds.min.y + j as f64 * dy,
                    bounds.min.z + k as f64 * dz,
                );
                let id = idx(i, j, k);
                points[id] = p;
                values[id] = sdf(p);
            }
        }
    }

    // Consistent 6-tet split of each cube along the 0-6 diagonal.
    const TETS: [[usize; 4]; 6] = [
        [0, 1, 2, 6],
        [0, 2, 3, 6],
        [0, 3, 7, 6],
        [0, 7, 4, 6],
        [0, 4, 5, 6],
        [0, 5, 1, 6],
    ];
    const CORNER: [[usize; 3]; 8] = [
        [0, 0, 0],
        [1, 0, 0],
        [1, 1, 0],
        [0, 1, 0],
        [0, 0, 1],
        [1, 0, 1],
        [1, 1, 1],
        [0, 1, 1],
    ];

    let mut verts: Vec<Vec3> = Vec::new();
    let mut tris: Vec<[u32; 3]> = Vec::new();
    let mut edge_map: HashMap<(usize, usize), u32> = HashMap::new();

    let sdf_ref = &sdf;
    let mut cut = |i0: usize, i1: usize, verts: &mut Vec<Vec3>| -> u32 {
        let key = if i0 < i1 { (i0, i1) } else { (i1, i0) };
        if let Some(&id) = edge_map.get(&key) {
            return id;
        }
        let v0 = values[i0];
        let v1 = values[i1];
        let t = if (v0 - v1).abs() < 1e-18 {
            0.5
        } else {
            (v0 / (v0 - v1)).clamp(0.0, 1.0)
        };
        let p = points[i0].lerp(points[i1], t);
        let id = verts.len() as u32;
        verts.push(p);
        edge_map.insert(key, id);
        id
    };

    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                let mut cid = [0usize; 8];
                for (c, off) in CORNER.iter().enumerate() {
                    cid[c] = idx(i + off[0], j + off[1], k + off[2]);
                }
                for tet in TETS {
                    let ids = [cid[tet[0]], cid[tet[1]], cid[tet[2]], cid[tet[3]]];
                    polygonise_tet(&ids, &values, &mut verts, &mut tris, &mut cut, sdf_ref);
                }
            }
        }
    }

    SurfaceMesh::new(verts, tris)
}

fn polygonise_tet<F, S>(
    ids: &[usize; 4],
    values: &[f64],
    verts: &mut Vec<Vec3>,
    tris: &mut Vec<[u32; 3]>,
    cut: &mut F,
    sdf: &S,
) where
    F: FnMut(usize, usize, &mut Vec<Vec3>) -> u32,
    S: Fn(Vec3) -> f64,
{
    let mut inside = [false; 4];
    let mut n_in = 0;
    for i in 0..4 {
        inside[i] = values[ids[i]] < 0.0;
        if inside[i] {
            n_in += 1;
        }
    }
    if n_in == 0 || n_in == 4 {
        return;
    }

    let emit = |a: u32, b: u32, mut c: u32, verts: &[Vec3], tris: &mut Vec<[u32; 3]>| {
        let pa = verts[a as usize];
        let pb = verts[b as usize];
        let pc = verts[c as usize];
        let n = triangle_normal(pa, pb, pc);
        if n.norm() <= 1e-16 {
            return;
        }
        let mid = (pa + pb + pc) / 3.0;
        let step = n.normalized() * 1e-3;
        let mut ib = b;
        if sdf(mid + step) < sdf(mid - step) {
            std::mem::swap(&mut ib, &mut c);
        }
        tris.push([a, ib, c]);
    };

    if n_in == 1 || n_in == 3 {
        let flip = n_in == 3;
        let mut lone = 0;
        for (i, flag) in inside.iter().enumerate() {
            if *flag != flip {
                lone = i;
                break;
            }
        }
        let others: Vec<usize> = (0..4).filter(|&i| i != lone).collect();
        let a = cut(ids[lone], ids[others[0]], verts);
        let b = cut(ids[lone], ids[others[1]], verts);
        let c = cut(ids[lone], ids[others[2]], verts);
        emit(a, b, c, verts, tris);
    } else {
        let mut inn = [0usize; 2];
        let mut out = [0usize; 2];
        let mut ni = 0;
        let mut no = 0;
        for (i, flag) in inside.iter().enumerate() {
            if *flag {
                inn[ni] = i;
                ni += 1;
            } else {
                out[no] = i;
                no += 1;
            }
        }
        let a = cut(ids[inn[0]], ids[out[0]], verts);
        let b = cut(ids[inn[0]], ids[out[1]], verts);
        let c = cut(ids[inn[1]], ids[out[1]], verts);
        let d = cut(ids[inn[1]], ids[out[0]], verts);
        emit(a, b, c, verts, tris);
        emit(a, c, d, verts, tris);
    }
}

fn shares_same_directed_edge(a: [u32; 3], b: [u32; 3]) -> bool {
    let ea = [(a[0], a[1]), (a[1], a[2]), (a[2], a[0])];
    let eb = [(b[0], b[1]), (b[1], b[2]), (b[2], b[0])];
    for (x0, x1) in ea {
        for (y0, y1) in eb {
            if x0 == y0 && x1 == y1 {
                return true;
            }
        }
    }
    false
}
