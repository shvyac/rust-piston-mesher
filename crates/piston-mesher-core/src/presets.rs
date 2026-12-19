//! Built-in CAD presets generated from analytic signed-distance fields.

use crate::math::{Aabb, Vec3};
use crate::surface::{mesh_from_sdf, SurfaceMesh};

pub const PISTON_BORE_MM: f64 = 86.0;
pub const PISTON_OD_MM: f64 = 85.9;
pub const PISTON_SKIRT_HEIGHT_MM: f64 = 55.0;
pub const PISTON_COMPRESSION_HEIGHT_MM: f64 = 32.0;
pub const PISTON_PIN_DIAMETER_MM: f64 = 20.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PresetKind {
    EnginePiston,
    HollowCylinder,
    CantileverBracket,
}

impl PresetKind {
    pub fn parse(name: &str) -> Option<Self> {
        match name {
            "piston" | "engine-piston" | "86mm" => Some(Self::EnginePiston),
            "cylinder" | "hollow-cylinder" => Some(Self::HollowCylinder),
            "bracket" | "cantilever" | "cantilever-bracket" => Some(Self::CantileverBracket),
            _ => None,
        }
    }

    pub fn id(self) -> &'static str {
        match self {
            Self::EnginePiston => "piston",
            Self::HollowCylinder => "cylinder",
            Self::CantileverBracket => "bracket",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::EnginePiston => "86mm Engine Piston (mbd-rust)",
            Self::HollowCylinder => "Hollow Cylinder",
            Self::CantileverBracket => "Cantilever Bracket",
        }
    }
}

#[derive(Clone, Debug)]
pub struct PresetMeta {
    pub kind: PresetKind,
    pub axis: usize,
    pub crown_coord: f64,
    pub outer_radius: f64,
    pub pin_axis: usize,
    pub pin_center: Vec3,
    pub pin_radius: f64,
    pub skirt_z_max: f64,
}

pub fn preset_surface(kind: PresetKind) -> (SurfaceMesh, PresetMeta) {
    match kind {
        PresetKind::EnginePiston => {
            let mesh = mesh_from_sdf(piston_sdf, piston_bounds(), 1.20);
            let meta = PresetMeta {
                kind,
                axis: 2,
                crown_coord: PISTON_SKIRT_HEIGHT_MM,
                outer_radius: PISTON_OD_MM * 0.5,
                pin_axis: 0,
                pin_center: Vec3::new(
                    0.0,
                    0.0,
                    PISTON_SKIRT_HEIGHT_MM - PISTON_COMPRESSION_HEIGHT_MM,
                ),
                pin_radius: PISTON_PIN_DIAMETER_MM * 0.5,
                skirt_z_max: 28.0,
            };
            (mesh, meta)
        }
        PresetKind::HollowCylinder => {
            let mesh = mesh_from_sdf(hollow_cylinder_sdf, hollow_bounds(), 1.35);
            let meta = PresetMeta {
                kind,
                axis: 2,
                crown_coord: 48.0,
                outer_radius: 20.0,
                pin_axis: 2,
                pin_center: Vec3::new(0.0, 0.0, 24.0),
                pin_radius: 12.0,
                skirt_z_max: 48.0,
            };
            (mesh, meta)
        }
        PresetKind::CantileverBracket => {
            let mesh = mesh_from_sdf(bracket_sdf, bracket_bounds(), 1.25);
            let meta = PresetMeta {
                kind,
                axis: 2,
                crown_coord: 8.0,
                outer_radius: 40.0,
                pin_axis: 1,
                pin_center: Vec3::new(8.0, 18.0, 28.0),
                pin_radius: 5.0,
                skirt_z_max: 8.0,
            };
            (mesh, meta)
        }
    }
}

fn piston_bounds() -> Aabb {
    Aabb {
        min: Vec3::new(-46.0, -46.0, -2.0),
        max: Vec3::new(46.0, 46.0, 58.0),
    }
}

fn hollow_bounds() -> Aabb {
    Aabb {
        min: Vec3::new(-23.0, -23.0, -2.0),
        max: Vec3::new(23.0, 23.0, 51.0),
    }
}

fn bracket_bounds() -> Aabb {
    Aabb {
        min: Vec3::new(-2.0, -2.0, -2.0),
        max: Vec3::new(74.0, 40.0, 50.0),
    }
}

fn sd_cylinder_z(p: Vec3, radius: f64, z0: f64, z1: f64) -> f64 {
    let radial = (p.x * p.x + p.y * p.y).sqrt() - radius;
    let zc = 0.5 * (z0 + z1);
    let zh = 0.5 * (z1 - z0);
    let axial = (p.z - zc).abs() - zh;
    let outside = radial.max(0.0).hypot(axial.max(0.0));
    let inside = radial.max(axial).min(0.0);
    outside + inside
}

fn sd_cylinder_x(p: Vec3, radius: f64, x0: f64, x1: f64, cy: f64, cz: f64) -> f64 {
    let radial = ((p.y - cy).powi(2) + (p.z - cz).powi(2)).sqrt() - radius;
    let xc = 0.5 * (x0 + x1);
    let xh = 0.5 * (x1 - x0);
    let axial = (p.x - xc).abs() - xh;
    let outside = radial.max(0.0).hypot(axial.max(0.0));
    let inside = radial.max(axial).min(0.0);
    outside + inside
}

fn sd_cylinder_y(p: Vec3, radius: f64, y0: f64, y1: f64, cx: f64, cz: f64) -> f64 {
    let radial = ((p.x - cx).powi(2) + (p.z - cz).powi(2)).sqrt() - radius;
    let yc = 0.5 * (y0 + y1);
    let yh = 0.5 * (y1 - y0);
    let axial = (p.y - yc).abs() - yh;
    let outside = radial.max(0.0).hypot(axial.max(0.0));
    let inside = radial.max(axial).min(0.0);
    outside + inside
}

fn sd_box(p: Vec3, bmin: Vec3, bmax: Vec3) -> f64 {
    let c = (bmin + bmax) * 0.5;
    let h = (bmax - bmin) * 0.5;
    let q = (p - c).abs() - h;
    let outside = Vec3::new(q.x.max(0.0), q.y.max(0.0), q.z.max(0.0)).norm();
    let inside = q.x.max(q.y).max(q.z).min(0.0);
    outside + inside
}

fn subtract(a: f64, b: f64) -> f64 {
    a.max(-b)
}

fn union(a: f64, b: f64) -> f64 {
    a.min(b)
}

fn groove_cutter(p: Vec3, r_outer: f64, depth: f64, z0: f64, z1: f64) -> f64 {
    let r = (p.x * p.x + p.y * p.y).sqrt();
    let radial = (r_outer - depth - r).max(r - (r_outer + 0.8));
    let axial = (z0 - p.z).max(p.z - z1);
    radial.max(axial)
}

/// 86 mm mbd-rust engine piston: crown, three ring grooves, 20 mm wrist-pin bore,
/// under-crown cavity, pin bosses, and slipper skirt cutouts.
pub fn piston_sdf(p: Vec3) -> f64 {
    let od_r = PISTON_OD_MM * 0.5;
    let height = PISTON_SKIRT_HEIGHT_MM;
    let pin_z = height - PISTON_COMPRESSION_HEIGHT_MM;
    let pin_r = PISTON_PIN_DIAMETER_MM * 0.5;

    let mut d = sd_cylinder_z(p, od_r, 0.0, height);

    // Three ring grooves in the crown land.
    d = subtract(d, groove_cutter(p, od_r, 3.6, 50.6, 52.0));
    d = subtract(d, groove_cutter(p, od_r, 3.6, 47.6, 49.0));
    d = subtract(d, groove_cutter(p, od_r, 3.8, 43.4, 45.8));

    // Under-crown cavity, leaving ~5 mm crown thickness and pin-boss material.
    let cavity = sd_cylinder_z(p, 33.2, -1.0, 50.0);
    let boss = sd_cylinder_x(p, 16.4, -od_r - 0.4, od_r + 0.4, 0.0, pin_z);
    let void = cavity.max(-boss);
    d = subtract(d, void);

    // Wrist-pin bore through the bosses.
    let pin = sd_cylinder_x(p, pin_r, -od_r - 1.0, od_r + 1.0, 0.0, pin_z);
    d = subtract(d, pin);

    // Slipper cutouts on the pin-axis sides of the skirt.
    let slip_l = sd_box(
        p,
        Vec3::new(-od_r - 1.0, -od_r - 1.0, -1.0),
        Vec3::new(-27.5, od_r + 1.0, 16.5),
    );
    let slip_r = sd_box(
        p,
        Vec3::new(27.5, -od_r - 1.0, -1.0),
        Vec3::new(od_r + 1.0, od_r + 1.0, 16.5),
    );
    d = subtract(d, slip_l);
    d = subtract(d, slip_r);
    d
}

pub fn hollow_cylinder_sdf(p: Vec3) -> f64 {
    let outer = sd_cylinder_z(p, 20.0, 0.0, 48.0);
    let inner = sd_cylinder_z(p, 12.0, -1.0, 49.0);
    subtract(outer, inner)
}

pub fn bracket_sdf(p: Vec3) -> f64 {
    let base = sd_box(p, Vec3::new(0.0, 0.0, 0.0), Vec3::new(72.0, 36.0, 8.0));
    let upright = sd_box(p, Vec3::new(0.0, 0.0, 0.0), Vec3::new(12.0, 36.0, 46.0));
    let rib = sd_box(p, Vec3::new(0.0, 14.0, 8.0), Vec3::new(28.0, 22.0, 22.0));
    let mut d = union(union(base, upright), rib);
    let hole = sd_cylinder_y(p, 5.0, -1.0, 37.0, 6.0, 30.0);
    d = subtract(d, hole);
    d
}
