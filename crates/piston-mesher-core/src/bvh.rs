//! AABB BVH for closest-point, ray hits, and inside/outside tests.

use crate::math::{Aabb, Vec3};

#[derive(Clone, Debug)]
struct Node {
    aabb: Aabb,
    left: u32,
    right: u32,
    start: u32,
    count: u32,
}

#[derive(Clone, Debug)]
pub struct TriBvh {
    nodes: Vec<Node>,
    order: Vec<u32>,
    tris: Vec<[u32; 3]>,
    verts: Vec<Vec3>,
}

impl TriBvh {
    pub fn build(verts: &[Vec3], tris: &[[u32; 3]]) -> Self {
        let mut order: Vec<u32> = (0..tris.len() as u32).collect();
        let mut nodes = Vec::new();
        if !tris.is_empty() {
            build_node(verts, tris, &mut order, 0, tris.len(), &mut nodes);
        }
        Self {
            nodes,
            order,
            tris: tris.to_vec(),
            verts: verts.to_vec(),
        }
    }

    pub fn closest_point(&self, p: Vec3) -> (Vec3, f64, u32) {
        if self.nodes.is_empty() {
            return (p, f64::INFINITY, 0);
        }
        let mut best_p = p;
        let mut best_d2 = f64::INFINITY;
        let mut best_tri = 0u32;
        let mut stack = vec![0u32];
        while let Some(ni) = stack.pop() {
            let node = &self.nodes[ni as usize];
            if aabb_distance2(&node.aabb, p) > best_d2 {
                continue;
            }
            if node.count > 0 {
                for k in 0..node.count {
                    let ti = self.order[(node.start + k) as usize];
                    let [ia, ib, ic] = self.tris[ti as usize];
                    let q = closest_point_triangle(
                        p,
                        self.verts[ia as usize],
                        self.verts[ib as usize],
                        self.verts[ic as usize],
                    );
                    let d2 = (q - p).norm2();
                    if d2 < best_d2 {
                        best_d2 = d2;
                        best_p = q;
                        best_tri = ti;
                    }
                }
            } else {
                stack.push(node.left);
                stack.push(node.right);
            }
        }
        (best_p, best_d2.sqrt(), best_tri)
    }

    pub fn unsigned_distance(&self, p: Vec3) -> f64 {
        self.closest_point(p).1
    }

    /// Signed distance: negative inside a closed outward-oriented mesh.
    pub fn signed_distance(&self, p: Vec3) -> f64 {
        let (q, dist, ti) = self.closest_point(p);
        if dist < 1e-14 {
            return 0.0;
        }
        let inside = self.contains(p);
        let _ = (q, ti);
        if inside {
            -dist
        } else {
            dist
        }
    }

    pub fn contains(&self, p: Vec3) -> bool {
        // Primary ray plus two fallbacks if the first hit is numerically ambiguous.
        let dirs = [
            Vec3::new(1.0, 0.000173, 0.000091),
            Vec3::new(0.000127, 1.0, 0.000083),
            Vec3::new(0.000071, 0.000119, 1.0),
        ];
        let first = self.ray_parity(p, dirs[0].normalized());
        let second = self.ray_parity(p, dirs[1].normalized());
        if first == second {
            return first;
        }
        let third = self.ray_parity(p, dirs[2].normalized());
        let votes = first as u8 + second as u8 + third as u8;
        votes >= 2
    }

    fn ray_parity(&self, origin: Vec3, dir: Vec3) -> bool {
        if self.nodes.is_empty() {
            return false;
        }
        let mut hits = 0u32;
        let mut stack = vec![0u32];
        while let Some(ni) = stack.pop() {
            let node = &self.nodes[ni as usize];
            if !ray_aabb(origin, dir, &node.aabb) {
                continue;
            }
            if node.count > 0 {
                for k in 0..node.count {
                    let ti = self.order[(node.start + k) as usize];
                    let [ia, ib, ic] = self.tris[ti as usize];
                    if ray_triangle(
                        origin,
                        dir,
                        self.verts[ia as usize],
                        self.verts[ib as usize],
                        self.verts[ic as usize],
                    ) {
                        hits += 1;
                    }
                }
            } else {
                stack.push(node.left);
                stack.push(node.right);
            }
        }
        hits % 2 == 1
    }
}

fn build_node(
    verts: &[Vec3],
    tris: &[[u32; 3]],
    order: &mut [u32],
    start: usize,
    end: usize,
    nodes: &mut Vec<Node>,
) -> u32 {
    let mut aabb = Aabb::empty();
    let mut centroid_aabb = Aabb::empty();
    for &ti in &order[start..end] {
        let [ia, ib, ic] = tris[ti as usize];
        let a = verts[ia as usize];
        let b = verts[ib as usize];
        let c = verts[ic as usize];
        aabb.include(a);
        aabb.include(b);
        aabb.include(c);
        centroid_aabb.include((a + b + c) / 3.0);
    }
    let idx = nodes.len() as u32;
    nodes.push(Node {
        aabb,
        left: 0,
        right: 0,
        start: start as u32,
        count: (end - start) as u32,
    });
    let count = end - start;
    if count <= 8 {
        return idx;
    }
    let ext = centroid_aabb.extent();
    let axis = if ext.x >= ext.y && ext.x >= ext.z {
        0
    } else if ext.y >= ext.z {
        1
    } else {
        2
    };
    let mid = 0.5 * (centroid_aabb.min.component(axis) + centroid_aabb.max.component(axis));
    let mut i = start;
    let mut j = end;
    while i < j {
        let ti = order[i];
        let [ia, ib, ic] = tris[ti as usize];
        let c = (verts[ia as usize] + verts[ib as usize] + verts[ic as usize]) / 3.0;
        if c.component(axis) < mid {
            i += 1;
        } else {
            j -= 1;
            order.swap(i, j);
        }
    }
    let mut split = i;
    if split == start || split == end {
        split = start + count / 2;
    }
    let left = build_node(verts, tris, order, start, split, nodes);
    let right = build_node(verts, tris, order, split, end, nodes);
    nodes[idx as usize].left = left;
    nodes[idx as usize].right = right;
    nodes[idx as usize].count = 0;
    idx
}

fn aabb_distance2(b: &Aabb, p: Vec3) -> f64 {
    let mut d2 = 0.0;
    for (pv, mn, mx) in [
        (p.x, b.min.x, b.max.x),
        (p.y, b.min.y, b.max.y),
        (p.z, b.min.z, b.max.z),
    ] {
        if pv < mn {
            let d = mn - pv;
            d2 += d * d;
        } else if pv > mx {
            let d = pv - mx;
            d2 += d * d;
        }
    }
    d2
}

fn ray_aabb(origin: Vec3, dir: Vec3, b: &Aabb) -> bool {
    let mut tmin: f64 = 0.0;
    let mut tmax: f64 = f64::INFINITY;
    for (o, d, mn, mx) in [
        (origin.x, dir.x, b.min.x, b.max.x),
        (origin.y, dir.y, b.min.y, b.max.y),
        (origin.z, dir.z, b.min.z, b.max.z),
    ] {
        if d.abs() < 1e-18 {
            if o < mn || o > mx {
                return false;
            }
        } else {
            let mut t1 = (mn - o) / d;
            let mut t2 = (mx - o) / d;
            if t1 > t2 {
                std::mem::swap(&mut t1, &mut t2);
            }
            tmin = tmin.max(t1);
            tmax = tmax.min(t2);
            if tmin > tmax {
                return false;
            }
        }
    }
    tmax >= 0.0
}

fn ray_triangle(orig: Vec3, dir: Vec3, a: Vec3, b: Vec3, c: Vec3) -> bool {
    // Möller–Trumbore, counting only hits strictly in front of the origin.
    let e1 = b - a;
    let e2 = c - a;
    let pvec = dir.cross(e2);
    let det = e1.dot(pvec);
    if det.abs() < 1e-14 {
        return false;
    }
    let inv = 1.0 / det;
    let tvec = orig - a;
    let u = tvec.dot(pvec) * inv;
    if !(0.0..=1.0).contains(&u) {
        return false;
    }
    let qvec = tvec.cross(e1);
    let v = dir.dot(qvec) * inv;
    if v < 0.0 || u + v > 1.0 {
        return false;
    }
    let t = e2.dot(qvec) * inv;
    t > 1e-10
}

pub fn closest_point_triangle(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Vec3 {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return a + ab * v;
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return a + ac * w;
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return b + (c - b) * w;
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    a + ab * v + ac * w
}
