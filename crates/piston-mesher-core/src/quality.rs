//! Tetrahedral quality metrics.

use crate::math::{tet_signed_volume, triangle_area, Vec3};
use crate::mesh::VolumeMesh;
use crate::mesher::{count_inverted, mesh_volume};
use serde::Serialize;

#[derive(Clone, Debug, Serialize)]
pub struct ElementQuality {
    pub radius_ratio: f64,
    pub scaled_jacobian: f64,
    pub aspect_ratio: f64,
    pub min_dihedral_deg: f64,
    pub max_dihedral_deg: f64,
    pub volume: f64,
}

#[derive(Clone, Debug, Serialize)]
pub struct QualitySummary {
    pub min_quality: f64,
    pub mean_quality: f64,
    pub max_quality: f64,
    pub min_scaled_jacobian: f64,
    pub mean_scaled_jacobian: f64,
    pub max_aspect_ratio: f64,
    pub min_dihedral_deg: f64,
    pub max_dihedral_deg: f64,
    pub inverted: usize,
    pub histogram: [u32; 10],
}

pub fn element_quality(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> ElementQuality {
    let volume = tet_signed_volume(a, b, c, d);
    let vabs = volume.abs();
    let edges = [
        (b - a).norm(),
        (c - a).norm(),
        (d - a).norm(),
        (c - b).norm(),
        (d - b).norm(),
        (d - c).norm(),
    ];
    let areas = [
        triangle_area(a, b, c),
        triangle_area(a, b, d),
        triangle_area(a, c, d),
        triangle_area(b, c, d),
    ];
    let area_sum: f64 = areas.iter().sum();
    let r_in = if area_sum > 1e-18 {
        3.0 * vabs / area_sum
    } else {
        0.0
    };
    let r_circ = circumradius(a, b, c, d, vabs);
    let radius_ratio = if r_circ > 1e-18 {
        (3.0 * r_in / r_circ).clamp(0.0, 1.0)
    } else {
        0.0
    };

    let scaled_jacobian = min_scaled_jacobian(a, b, c, d, volume);
    let longest = edges.iter().cloned().fold(0.0, f64::max);
    let aspect_ratio = if r_in > 1e-18 {
        longest / (2.0 * 6.0_f64.sqrt() * r_in)
    } else {
        1e6
    };
    let (min_dihedral_deg, max_dihedral_deg) = dihedral_range(a, b, c, d);

    ElementQuality {
        radius_ratio: if volume > 0.0 { radius_ratio } else { 0.0 },
        scaled_jacobian: if volume > 0.0 {
            scaled_jacobian
        } else {
            -scaled_jacobian.abs()
        },
        aspect_ratio,
        min_dihedral_deg,
        max_dihedral_deg,
        volume,
    }
}

pub fn evaluate_mesh(mesh: &VolumeMesh) -> (Vec<ElementQuality>, QualitySummary) {
    if mesh.order.is_hex() {
        return evaluate_hex_mesh(mesh);
    }
    let mut elems = Vec::with_capacity(mesh.tets.len());
    let mut histogram = [0u32; 10];
    let mut min_q: f64 = 1.0;
    let mut max_q: f64 = 0.0;
    let mut sum_q: f64 = 0.0;
    let mut min_j: f64 = 1.0;
    let mut sum_j: f64 = 0.0;
    let mut max_ar: f64 = 0.0;
    let mut min_dih: f64 = 180.0;
    let mut max_dih: f64 = 0.0;

    for t in &mesh.tets {
        let q = element_quality(
            mesh.nodes[t[0] as usize],
            mesh.nodes[t[1] as usize],
            mesh.nodes[t[2] as usize],
            mesh.nodes[t[3] as usize],
        );
        let bucket = ((q.radius_ratio * 10.0).floor() as usize).min(9);
        histogram[bucket] += 1;
        min_q = min_q.min(q.radius_ratio);
        max_q = max_q.max(q.radius_ratio);
        sum_q += q.radius_ratio;
        min_j = min_j.min(q.scaled_jacobian);
        sum_j += q.scaled_jacobian;
        max_ar = max_ar.max(q.aspect_ratio);
        min_dih = min_dih.min(q.min_dihedral_deg);
        max_dih = max_dih.max(q.max_dihedral_deg);
        elems.push(q);
    }
    let n = elems.len().max(1) as f64;
    let summary = QualitySummary {
        min_quality: if elems.is_empty() { 0.0 } else { min_q },
        mean_quality: sum_q / n,
        max_quality: max_q,
        min_scaled_jacobian: if elems.is_empty() { 0.0 } else { min_j },
        mean_scaled_jacobian: sum_j / n,
        max_aspect_ratio: max_ar,
        min_dihedral_deg: if elems.is_empty() { 0.0 } else { min_dih },
        max_dihedral_deg: max_dih,
        inverted: count_inverted(mesh),
        histogram,
    };
    (elems, summary)
}

fn evaluate_hex_mesh(mesh: &VolumeMesh) -> (Vec<ElementQuality>, QualitySummary) {
    let mut elems = Vec::with_capacity(mesh.hexes.len());
    let mut histogram = [0u32; 10];
    let mut min_q: f64 = 1.0;
    let mut max_q: f64 = -1.0;
    let mut sum_q: f64 = 0.0;
    let mut min_j: f64 = 1.0;
    let mut sum_j: f64 = 0.0;

    for hx in &mesh.hexes {
        let sj = crate::hexmesh::hex_scaled_jacobian(&mesh.nodes, hx);
        let volume = crate::hexmesh::hex_volume(&mesh.nodes, hx);
        let qdisp = sj.clamp(0.0, 1.0);
        let bucket = ((qdisp * 10.0).floor() as usize).min(9);
        histogram[bucket] += 1;
        min_q = min_q.min(sj);
        max_q = max_q.max(sj);
        sum_q += sj;
        min_j = min_j.min(sj);
        sum_j += sj;
        elems.push(ElementQuality {
            radius_ratio: qdisp,
            scaled_jacobian: sj,
            aspect_ratio: if sj.abs() > 1e-9 { 1.0 / sj.abs() } else { 1e6 },
            min_dihedral_deg: 0.0,
            max_dihedral_deg: 0.0,
            volume,
        });
    }
    let n = elems.len().max(1) as f64;
    let summary = QualitySummary {
        min_quality: if elems.is_empty() { 0.0 } else { min_q },
        mean_quality: sum_q / n,
        max_quality: if elems.is_empty() { 0.0 } else { max_q },
        min_scaled_jacobian: if elems.is_empty() { 0.0 } else { min_j },
        mean_scaled_jacobian: sum_j / n,
        max_aspect_ratio: 0.0,
        min_dihedral_deg: 0.0,
        max_dihedral_deg: 0.0,
        inverted: count_inverted(mesh),
        histogram,
    };
    (elems, summary)
}

pub fn volume_report(cad_mm3: f64, mesh: &VolumeMesh) -> (f64, f64, f64) {
    let fe = mesh_volume(mesh).abs();
    let err = if cad_mm3 > 1e-12 {
        (fe - cad_mm3).abs() / cad_mm3 * 100.0
    } else {
        0.0
    };
    (cad_mm3, fe, err)
}

fn min_scaled_jacobian(a: Vec3, b: Vec3, c: Vec3, d: Vec3, volume: f64) -> f64 {
    let corners = [
        (a, b, c, d),
        (b, c, a, d),
        (c, a, b, d),
        (d, a, c, b),
    ];
    let mut m = f64::INFINITY;
    let six_v = 6.0 * volume;
    for (p, q, r, s) in corners {
        let e1 = q - p;
        let e2 = r - p;
        let e3 = s - p;
        let denom = e1.norm() * e2.norm() * e3.norm();
        let sj = if denom > 1e-18 {
            (six_v / denom) * 2.0_f64.sqrt()
        } else {
            0.0
        };
        // Regular tet: 6V = a^3 / sqrt(2), product = a^3, so 6V/product = 1/sqrt(2),
        // times sqrt(2) = 1.
        m = m.min(sj);
    }
    m
}

fn circumradius(a: Vec3, b: Vec3, c: Vec3, d: Vec3, volume: f64) -> f64 {
    if volume < 1e-18 {
        return f64::INFINITY;
    }
    // Opposite-edge formula.
    let la = (b - a).norm();
    let laa = (d - c).norm();
    let lb = (c - a).norm();
    let lbb = (d - b).norm();
    let lc = (d - a).norm();
    let lcc = (c - b).norm();
    let aa = la * laa;
    let bb = lb * lbb;
    let cc = lc * lcc;
    let t1 = aa + bb + cc;
    let t2 = -aa + bb + cc;
    let t3 = aa - bb + cc;
    let t4 = aa + bb - cc;
    let prod = t1 * t2 * t3 * t4;
    if prod <= 0.0 {
        return f64::INFINITY;
    }
    prod.sqrt() / (24.0 * volume)
}

fn dihedral_range(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> (f64, f64) {
    let faces = [
        (a, b, c, d),
        (a, b, d, c),
        (a, c, d, b),
        (b, c, d, a),
    ];
    let normals: Vec<Vec3> = faces
        .iter()
        .map(|(p, q, r, opp)| {
            let mut n = (*q - *p).cross(*r - *p);
            if n.dot(*opp - *p) > 0.0 {
                n = -n;
            }
            n.normalized()
        })
        .collect();
    let pairs = [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)];
    let mut min_a: f64 = 180.0;
    let mut max_a: f64 = 0.0;
    for (i, j) in pairs {
        let cos = (-normals[i].dot(normals[j])).clamp(-1.0, 1.0);
        let ang = cos.acos().to_degrees();
        min_a = min_a.min(ang);
        max_a = max_a.max(ang);
    }
    (min_a, max_a)
}
