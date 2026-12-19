//! Automatic CROWN / WRIST_PIN / SKIRT node-set detection.

use crate::math::Vec3;
use crate::mesh::VolumeMesh;
use crate::presets::PresetMeta;
use serde::Serialize;

#[derive(Clone, Debug, Serialize)]
pub struct NodeSets {
    pub crown: Vec<u32>,
    pub wrist_pin: Vec<u32>,
    pub skirt: Vec<u32>,
}

#[derive(Clone, Copy, Debug)]
pub struct NodeSetTolerances {
    pub crown: f64,
    pub wrist_pin: f64,
    pub skirt: f64,
}

impl Default for NodeSetTolerances {
    fn default() -> Self {
        Self {
            crown: 1.6,
            wrist_pin: 1.4,
            skirt: 1.5,
        }
    }
}

pub fn detect_node_sets(
    mesh: &VolumeMesh,
    meta: Option<&PresetMeta>,
    tol: NodeSetTolerances,
) -> NodeSets {
    if mesh.nodes.is_empty() {
        return NodeSets {
            crown: vec![],
            wrist_pin: vec![],
            skirt: vec![],
        };
    }
    if let Some(meta) = meta {
        detect_with_meta(mesh, meta, tol)
    } else {
        detect_generic(mesh, tol)
    }
}

fn detect_with_meta(mesh: &VolumeMesh, meta: &PresetMeta, tol: NodeSetTolerances) -> NodeSets {
    let mut crown = Vec::new();
    let mut wrist = Vec::new();
    let mut skirt = Vec::new();
    let axis = meta.axis;

    for (i, p) in mesh.nodes.iter().enumerate() {
        let on_boundary = mesh.boundary_nodes.get(i).copied().unwrap_or(true);
        if !on_boundary {
            continue;
        }
        let coord = p.component(axis);
        if (coord - meta.crown_coord).abs() <= tol.crown {
            crown.push(i as u32);
        }

        let pin_r = distance_to_axis(*p, meta.pin_center, meta.pin_axis);
        if (pin_r - meta.pin_radius).abs() <= tol.wrist_pin {
            // Keep nodes that actually sit on the bore, not the outer skin.
            let radial = radial_about_axis(*p, axis);
            if radial < meta.outer_radius - 1.0 || meta.kind != crate::presets::PresetKind::EnginePiston
            {
                wrist.push(i as u32);
            }
        }

        let r = radial_about_axis(*p, axis);
        if (r - meta.outer_radius).abs() <= tol.skirt && coord <= meta.skirt_z_max + tol.skirt {
            skirt.push(i as u32);
        }
    }
    NodeSets {
        crown,
        wrist_pin: wrist,
        skirt,
    }
}

fn detect_generic(mesh: &VolumeMesh, tol: NodeSetTolerances) -> NodeSets {
    let axis = detect_axis(mesh);
    let mut min_c = f64::INFINITY;
    let mut max_c = f64::NEG_INFINITY;
    let mut radii = Vec::new();
    for (i, p) in mesh.nodes.iter().enumerate() {
        if !mesh.boundary_nodes.get(i).copied().unwrap_or(true) {
            continue;
        }
        let c = p.component(axis);
        min_c = min_c.min(c);
        max_c = max_c.max(c);
        radii.push(radial_about_axis(*p, axis));
    }
    radii.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let outer = if radii.is_empty() {
        1.0
    } else {
        radii[(radii.len() as f64 * 0.92) as usize]
    };

    let mut crown = Vec::new();
    let mut skirt = Vec::new();
    let height = (max_c - min_c).max(1.0);
    for (i, p) in mesh.nodes.iter().enumerate() {
        if !mesh.boundary_nodes.get(i).copied().unwrap_or(true) {
            continue;
        }
        let c = p.component(axis);
        if (c - max_c).abs() <= tol.crown.max(0.04 * height) {
            crown.push(i as u32);
        }
        let r = radial_about_axis(*p, axis);
        if (r - outer).abs() <= tol.skirt && c < min_c + 0.62 * height {
            skirt.push(i as u32);
        }
    }

    let wrist = detect_pin_bore(mesh, axis, outer, tol.wrist_pin);
    NodeSets {
        crown,
        wrist_pin: wrist,
        skirt,
    }
}

fn detect_axis(mesh: &VolumeMesh) -> usize {
    // Prefer the axis whose boundary radii are most concentrated (cylindrical).
    let mut best = 2usize;
    let mut best_score = f64::INFINITY;
    for axis in 0..3 {
        let mut rs = Vec::new();
        for (i, p) in mesh.nodes.iter().enumerate() {
            if mesh.boundary_nodes.get(i).copied().unwrap_or(true) {
                rs.push(radial_about_axis(*p, axis));
            }
        }
        if rs.len() < 8 {
            continue;
        }
        rs.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let outer = rs[(rs.len() as f64 * 0.9) as usize];
        let mut var = 0.0;
        let mut n = 0.0;
        for r in &rs {
            if *r > 0.7 * outer {
                var += (*r - outer).abs();
                n += 1.0;
            }
        }
        let score = if n > 0.0 { var / n } else { f64::INFINITY };
        if score < best_score {
            best_score = score;
            best = axis;
        }
    }
    best
}

fn detect_pin_bore(mesh: &VolumeMesh, piston_axis: usize, outer: f64, tol: f64) -> Vec<u32> {
    let candidates: Vec<usize> = (0..3).filter(|&a| a != piston_axis).collect();
    let mut best_nodes = Vec::new();
    let mut best_score = 0usize;

    for pin_axis in candidates {
        // Scan candidate bore centers along the piston axis.
        let mut coords: Vec<f64> = mesh
            .nodes
            .iter()
            .enumerate()
            .filter(|(i, _)| mesh.boundary_nodes.get(*i).copied().unwrap_or(true))
            .map(|(_, p)| p.component(piston_axis))
            .collect();
        coords.sort_by(|a, b| a.partial_cmp(b).unwrap());
        if coords.is_empty() {
            continue;
        }
        let cmin = coords[0];
        let cmax = *coords.last().unwrap();
        for s in 0..9 {
            let t = (s as f64 + 0.5) / 9.0;
            let c = cmin + t * (cmax - cmin);
            let mut center = Vec3::ZERO;
            match piston_axis {
                0 => center.x = c,
                1 => center.y = c,
                _ => center.z = c,
            }
            // Estimate radius from interior boundary nodes near this station.
            let mut samples = Vec::new();
            for (i, p) in mesh.nodes.iter().enumerate() {
                if !mesh.boundary_nodes.get(i).copied().unwrap_or(true) {
                    continue;
                }
                if (p.component(piston_axis) - c).abs() > 0.18 * (cmax - cmin).max(1.0) {
                    continue;
                }
                if radial_about_axis(*p, piston_axis) > outer - 1.5 {
                    continue;
                }
                samples.push(distance_to_axis(*p, center, pin_axis));
            }
            if samples.len() < 12 {
                continue;
            }
            samples.sort_by(|a, b| a.partial_cmp(b).unwrap());
            let r_est = samples[samples.len() / 5];
            if r_est < 1.0 || r_est > 0.55 * outer {
                continue;
            }
            let mut nodes = Vec::new();
            for (i, p) in mesh.nodes.iter().enumerate() {
                if !mesh.boundary_nodes.get(i).copied().unwrap_or(true) {
                    continue;
                }
                let d = distance_to_axis(*p, center, pin_axis);
                if (d - r_est).abs() <= tol
                    && radial_about_axis(*p, piston_axis) < outer - 0.8
                {
                    nodes.push(i as u32);
                }
            }
            if nodes.len() > best_score {
                best_score = nodes.len();
                best_nodes = nodes;
            }
        }
    }
    best_nodes
}

fn radial_about_axis(p: Vec3, axis: usize) -> f64 {
    match axis {
        0 => (p.y * p.y + p.z * p.z).sqrt(),
        1 => (p.x * p.x + p.z * p.z).sqrt(),
        _ => (p.x * p.x + p.y * p.y).sqrt(),
    }
}

fn distance_to_axis(p: Vec3, center: Vec3, axis: usize) -> f64 {
    let d = p - center;
    match axis {
        0 => (d.y * d.y + d.z * d.z).sqrt(),
        1 => (d.x * d.x + d.z * d.z).sqrt(),
        _ => (d.x * d.x + d.y * d.y).sqrt(),
    }
}
