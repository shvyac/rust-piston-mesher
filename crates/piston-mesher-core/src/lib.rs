//! 3D hexahedral and tetrahedral finite-element mesher for piston CAD surfaces.

pub mod bvh;
pub mod engine;
pub mod hexmesh;
pub mod export;
pub mod math;
pub mod mesh;
pub mod mesher;
pub mod nodesets;
pub mod obj;
pub mod presets;
pub mod quality;
pub mod stl;
pub mod surface;

#[cfg(target_arch = "wasm32")]
mod wasm_api;

pub use engine::{MeshStats, Session};
pub use mesh::ElementOrder;
pub use presets::PresetKind;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::obj::{parse_obj, write_obj};
    use crate::stl::{parse_stl, write_binary_stl};

    #[test]
    fn preset_piston_surface_is_closed() {
        let (mesh, _) = presets::preset_surface(PresetKind::EnginePiston);
        assert!(mesh.triangles.len() > 500, "piston CAD too coarse");
        assert!(mesh.is_closed_manifold(), "piston CAD is not a closed manifold");
        assert!(mesh.volume() > 10_000.0, "piston volume too small: {}", mesh.volume());
    }

    #[test]
    fn stl_roundtrip_binary() {
        let (mesh, _) = presets::preset_surface(PresetKind::HollowCylinder);
        let bytes = write_binary_stl(&mesh);
        let parsed = parse_stl(&bytes).expect("binary stl");
        assert_eq!(parsed.triangles.len(), mesh.triangles.len());
        assert!((parsed.volume() - mesh.volume()).abs() / mesh.volume().abs() < 1e-4);
    }

    #[test]
    fn obj_roundtrip() {
        let (mesh, _) = presets::preset_surface(PresetKind::CantileverBracket);
        let text = write_obj(&mesh);
        let parsed = parse_obj(text.as_bytes()).expect("obj");
        assert_eq!(parsed.triangles.len(), mesh.triangles.len());
    }
}
