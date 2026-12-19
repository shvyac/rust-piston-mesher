//! High-level mesher session used by native tests and the WASM UI.

use crate::export::{export_calculix, export_gmsh, export_json, export_vtk, DENSITY_KG_M3};
use crate::mesh::{ElementOrder, VolumeMesh};
use crate::mesher::{
    extract_boundary_triangles, generate_volume_mesh, mesh_volume, MeshParams,
};
use crate::nodesets::{detect_node_sets, NodeSetTolerances, NodeSets};
use crate::obj::parse_obj;
use crate::presets::{preset_surface, PresetKind, PresetMeta};
use crate::quality::{evaluate_mesh, volume_report, QualitySummary};
use crate::stl::parse_stl;
use crate::surface::SurfaceMesh;
use serde::Serialize;

#[derive(Clone, Debug, Serialize)]
pub struct MeshStats {
    pub nodes: usize,
    pub elements: usize,
    pub dof: usize,
    pub surface_triangles: usize,
    pub cad_triangles: usize,
    pub meshing_ms: f64,
    pub cad_volume_cm3: f64,
    pub mesh_volume_cm3: f64,
    pub volume_error_pct: f64,
    pub mass_g: f64,
    pub min_quality: f64,
    pub mean_quality: f64,
    pub min_scaled_jacobian: f64,
    pub inverted: usize,
    pub histogram: [u32; 10],
    pub crown_nodes: usize,
    pub wrist_pin_nodes: usize,
    pub skirt_nodes: usize,
    pub element_order: String,
    pub effective_h: f64,
    pub source: String,
}

pub struct Session {
    pub surface: SurfaceMesh,
    pub source: String,
    pub meta: Option<PresetMeta>,
    pub mesh: Option<VolumeMesh>,
    pub sets: NodeSets,
    pub quality: Vec<f64>,
    pub quality_summary: Option<QualitySummary>,
    pub stats: Option<MeshStats>,
    pub cad_volume_mm3: f64,
    pub last_params: MeshParams,
    pub tolerances: NodeSetTolerances,
}

impl Default for Session {
    fn default() -> Self {
        Self::new()
    }
}

impl Session {
    pub fn new() -> Self {
        let mut s = Self {
            surface: SurfaceMesh {
                vertices: vec![],
                triangles: vec![],
            },
            source: String::new(),
            meta: None,
            mesh: None,
            sets: NodeSets {
                crown: vec![],
                wrist_pin: vec![],
                skirt: vec![],
            },
            quality: vec![],
            quality_summary: None,
            stats: None,
            cad_volume_mm3: 0.0,
            last_params: MeshParams::default(),
            tolerances: NodeSetTolerances::default(),
        };
        let _ = s.load_preset("piston");
        s
    }

    pub fn load_preset(&mut self, name: &str) -> Result<(), String> {
        let kind = PresetKind::parse(name).ok_or_else(|| format!("Unknown preset '{name}'"))?;
        let (surface, meta) = preset_surface(kind);
        if surface.triangles.is_empty() {
            return Err("Preset surface extraction failed".into());
        }
        self.cad_volume_mm3 = surface.volume().abs();
        self.surface = surface;
        self.meta = Some(meta);
        self.source = kind.label().to_string();
        self.mesh = None;
        self.stats = None;
        Ok(())
    }

    pub fn load_bytes(&mut self, data: &[u8], filename: &str) -> Result<(), String> {
        let lower = filename.to_ascii_lowercase();
        let surface = if lower.ends_with(".obj") {
            parse_obj(data)?
        } else if lower.ends_with(".stl") {
            parse_stl(data)?
        } else if looks_obj(data) {
            parse_obj(data)?
        } else {
            parse_stl(data)?
        };
        if surface.triangles.len() < 4 {
            return Err("Imported surface has too few triangles".into());
        }
        self.cad_volume_mm3 = surface.volume().abs();
        self.surface = surface;
        self.meta = None;
        self.source = filename.to_string();
        self.mesh = None;
        self.stats = None;
        Ok(())
    }

    pub fn generate(
        &mut self,
        h: f64,
        order: &str,
        smoothing: usize,
        snap: bool,
    ) -> Result<MeshStats, String> {
        let t0 = now_ms();
        let params = MeshParams {
            target_size: h,
            order: ElementOrder::parse(order),
            smoothing_iters: smoothing.min(20),
            snap_boundary: snap,
        };
        let built = generate_volume_mesh(&self.surface, &params)?;
        self.last_params = params;
        self.cad_volume_mm3 = built.cad_volume_mm3;
        let (eq, summary) = evaluate_mesh(&built.mesh);
        self.quality = eq
            .iter()
            .map(|q| {
                if built.mesh.order.is_hex() {
                    q.scaled_jacobian
                } else {
                    q.radius_ratio
                }
            })
            .collect();
        self.quality_summary = Some(summary.clone());
        self.sets = detect_node_sets(&built.mesh, self.meta.as_ref(), self.tolerances);
        let elapsed = now_ms() - t0;
        let stats = self.make_stats(&built.mesh, &summary, built.effective_h, elapsed);
        self.mesh = Some(built.mesh);
        self.stats = Some(stats.clone());
        Ok(stats)
    }

    pub fn update_node_sets(&mut self, crown: f64, pin: f64, skirt: f64) -> Result<MeshStats, String> {
        self.tolerances = NodeSetTolerances {
            crown,
            wrist_pin: pin,
            skirt,
        };
        let mesh = self.mesh.as_ref().ok_or("Generate a mesh first")?;
        self.sets = detect_node_sets(mesh, self.meta.as_ref(), self.tolerances);
        if let Some(stats) = self.stats.as_mut() {
            stats.crown_nodes = self.sets.crown.len();
            stats.wrist_pin_nodes = self.sets.wrist_pin.len();
            stats.skirt_nodes = self.sets.skirt.len();
            return Ok(stats.clone());
        }
        Err("No stats available".into())
    }

    fn make_stats(
        &self,
        mesh: &VolumeMesh,
        summary: &QualitySummary,
        effective_h: f64,
        meshing_ms: f64,
    ) -> MeshStats {
        let (cad, fe, err) = volume_report(self.cad_volume_mm3, mesh);
        let cad_cm3 = cad / 1000.0;
        let fe_cm3 = fe / 1000.0;
        let mass_g = fe_cm3 * (DENSITY_KG_M3 / 1000.0);
        MeshStats {
            nodes: mesh.nodes.len(),
            elements: mesh.element_count(),
            dof: 3 * mesh.nodes.len(),
            surface_triangles: if mesh.order.is_hex() {
                crate::hexmesh::extract_boundary_quads(mesh).len()
            } else {
                extract_boundary_triangles(mesh).len()
            },
            cad_triangles: self.surface.triangles.len(),
            meshing_ms,
            cad_volume_cm3: cad_cm3,
            mesh_volume_cm3: fe_cm3,
            volume_error_pct: err,
            mass_g,
            min_quality: summary.min_quality,
            mean_quality: summary.mean_quality,
            min_scaled_jacobian: summary.min_scaled_jacobian,
            inverted: summary.inverted,
            histogram: summary.histogram,
            crown_nodes: self.sets.crown.len(),
            wrist_pin_nodes: self.sets.wrist_pin.len(),
            skirt_nodes: self.sets.skirt.len(),
            element_order: mesh.order.calculix_type().to_string(),
            effective_h,
            source: self.source.clone(),
        }
    }

    pub fn export_inp(&self) -> Result<String, String> {
        let mesh = self.mesh.as_ref().ok_or("Generate a mesh first")?;
        Ok(export_calculix(mesh, &self.sets))
    }
    pub fn export_msh(&self) -> Result<String, String> {
        let mesh = self.mesh.as_ref().ok_or("Generate a mesh first")?;
        Ok(export_gmsh(mesh, &self.sets))
    }
    pub fn export_vtk(&self) -> Result<String, String> {
        let mesh = self.mesh.as_ref().ok_or("Generate a mesh first")?;
        Ok(export_vtk(mesh, &self.quality))
    }
    pub fn export_json(&self) -> Result<String, String> {
        let mesh = self.mesh.as_ref().ok_or("Generate a mesh first")?;
        let q = self.quality_summary.as_ref().ok_or("Missing quality")?;
        Ok(export_json(mesh, &self.sets, q))
    }

    pub fn cad_positions(&self) -> Vec<f32> {
        flatten_nodes(&self.surface.vertices)
    }
    pub fn cad_indices(&self) -> Vec<u32> {
        self.surface
            .triangles
            .iter()
            .flat_map(|t| t.iter().copied())
            .collect()
    }
    pub fn positions(&self) -> Vec<f32> {
        self.mesh
            .as_ref()
            .map(|m| flatten_nodes(&m.nodes))
            .unwrap_or_default()
    }
    pub fn tet_corners(&self) -> Vec<u32> {
        self.cell_corners()
    }
    pub fn cell_corners(&self) -> Vec<u32> {
        self.mesh
            .as_ref()
            .map(|m| {
                if m.order.is_hex() {
                    m.hexes.iter().flat_map(|h| h.iter().copied()).collect()
                } else {
                    m.tets.iter().flat_map(|t| t.iter().copied()).collect()
                }
            })
            .unwrap_or_default()
    }
    pub fn corners_per_cell(&self) -> u32 {
        self.mesh
            .as_ref()
            .map(|m| m.order.corners_per_cell() as u32)
            .unwrap_or(8)
    }
    pub fn surface_indices(&self) -> Vec<u32> {
        self.mesh
            .as_ref()
            .map(|m| {
                extract_boundary_triangles(m)
                    .into_iter()
                    .flat_map(|t| t.into_iter())
                    .collect()
            })
            .unwrap_or_default()
    }
    pub fn quality_values(&self) -> Vec<f32> {
        self.quality.iter().map(|q| *q as f32).collect()
    }
    pub fn crown_ids(&self) -> Vec<u32> {
        self.sets.crown.clone()
    }
    pub fn wrist_ids(&self) -> Vec<u32> {
        self.sets.wrist_pin.clone()
    }
    pub fn skirt_ids(&self) -> Vec<u32> {
        self.sets.skirt.clone()
    }
}

fn flatten_nodes(nodes: &[crate::math::Vec3]) -> Vec<f32> {
    let mut out = Vec::with_capacity(nodes.len() * 3);
    for p in nodes {
        out.push(p.x as f32);
        out.push(p.y as f32);
        out.push(p.z as f32);
    }
    out
}

fn looks_obj(data: &[u8]) -> bool {
    let s = String::from_utf8_lossy(&data[..data.len().min(256)]);
    s.lines().any(|l| l.starts_with("v ") || l.starts_with("f "))
}

fn now_ms() -> f64 {
    #[cfg(target_arch = "wasm32")]
    {
        js_sys::Date::now()
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        use std::time::{SystemTime, UNIX_EPOCH};
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs_f64() * 1000.0)
            .unwrap_or(0.0)
    }
}

pub fn mesh_volume_mm3(mesh: &VolumeMesh) -> f64 {
    mesh_volume(mesh)
}
