use piston_mesher_core::engine::Session;
use piston_mesher_core::obj::write_obj;
use piston_mesher_core::presets::{preset_surface, PresetKind};
use piston_mesher_core::stl::{parse_stl, write_binary_stl};

fn mesh_preset(name: &str, h: f64, order: &str) -> Session {
    let mut s = Session::new();
    s.load_preset(name).unwrap();
    s.generate(h, order, 3, true).unwrap();
    s
}

#[test]
fn parse_ascii_stl_and_obj() {
    let ascii = b"solid cube
facet normal 0 0 1
  outer loop
    vertex 0 0 0
    vertex 1 0 0
    vertex 0 1 0
  endloop
endfacet
endsolid cube
";
    let mesh = parse_stl(ascii).expect("ascii stl");
    assert_eq!(mesh.triangles.len(), 1);

    let obj = b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 2 3 4\nf 3 1 4\n";
    let parsed = piston_mesher_core::obj::parse_obj(obj).expect("obj tetra");
    assert_eq!(parsed.triangles.len(), 4);
    let mut s = Session::new();
    s.load_bytes(obj, "tet.obj").unwrap();
    assert_eq!(s.surface.triangles.len(), 4);
}

#[test]
fn hollow_cylinder_tet4_and_tet10() {
    for order in ["TET4", "TET10"] {
        let s = mesh_preset("cylinder", 4.0, order);
        let stats = s.stats.as_ref().unwrap();
        assert!(stats.nodes > 20, "{order} nodes {}", stats.nodes);
        assert!(stats.elements > 20, "{order} tets {}", stats.elements);
        assert_eq!(stats.dof, 3 * stats.nodes);
        assert_eq!(stats.inverted, 0, "{order} inverted");
        assert!(
            stats.volume_error_pct < 18.0,
            "{order} volume error {}",
            stats.volume_error_pct
        );
        assert!(stats.crown_nodes > 0, "{order} crown empty");
        assert!(stats.wrist_pin_nodes > 0, "{order} wrist/inner empty");
        let mesh = s.mesh.as_ref().unwrap();
        if order == "TET10" {
            assert!(mesh.elements.iter().all(|e| e.len() == 10));
            assert!(mesh.nodes.len() > mesh.tets.len());
        } else {
            assert!(mesh.elements.iter().all(|e| e.len() == 4));
        }
    }
}

#[test]
fn default_piston_tet4_and_tet10() {
    for order in ["TET4", "TET10"] {
        let s = mesh_preset("piston", 5.0, order);
        let stats = s.stats.as_ref().unwrap();
        println!(
            "piston {order}: nodes={} tets={} dof={} vol_err={:.2}% min_q={:.3} mean_q={:.3} t={:.1}ms crown={} pin={} skirt={}",
            stats.nodes,
            stats.elements,
            stats.dof,
            stats.volume_error_pct,
            stats.min_quality,
            stats.mean_quality,
            stats.meshing_ms,
            stats.crown_nodes,
            stats.wrist_pin_nodes,
            stats.skirt_nodes
        );
        assert!(stats.nodes > 80, "{order} too few nodes");
        assert!(stats.elements > 80, "{order} too few tets");
        assert_eq!(stats.inverted, 0);
        assert!(
            stats.volume_error_pct < 25.0,
            "{order} piston volume error {}",
            stats.volume_error_pct
        );
        assert!(stats.crown_nodes > 0, "CROWN empty");
        assert!(stats.wrist_pin_nodes > 0, "WRIST_PIN empty");
        assert!(stats.skirt_nodes > 0, "SKIRT empty");
        assert!(stats.mean_quality > 0.15, "mean quality too low");
    }
}

#[test]
fn exporters_have_valid_syntax() {
    let s = mesh_preset("cylinder", 5.0, "TET4");
    let inp = s.export_inp().unwrap();
    assert!(inp.contains("*NODE"));
    assert!(inp.contains("*ELEMENT, TYPE=C3D4"));
    assert!(inp.contains("*NSET, NSET=CROWN"));
    assert!(inp.contains("*NSET, NSET=WRIST_PIN"));
    assert!(inp.contains("*MATERIAL"));

    let msh = s.export_msh().unwrap();
    assert!(msh.contains("$MeshFormat\n2.2 0 8"));
    assert!(msh.contains("$Nodes"));
    assert!(msh.contains("$Elements"));
    assert!(msh.contains("CROWN"));

    let vtk = s.export_vtk().unwrap();
    assert!(vtk.contains("DATASET UNSTRUCTURED_GRID"));
    assert!(vtk.contains("CELL_TYPES"));
    assert!(vtk.contains("SCALARS quality"));
    assert!(vtk.lines().any(|l| l.trim() == "10"));

    let json = s.export_json().unwrap();
    let v: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(v["element_type"], "C3D4");
    assert!(v["nodes"].as_array().unwrap().len() > 10);
    assert!(!v["node_sets"]["CROWN"].as_array().unwrap().is_empty());

    let s10 = mesh_preset("cylinder", 5.0, "TET10");
    let inp10 = s10.export_inp().unwrap();
    assert!(inp10.contains("*ELEMENT, TYPE=C3D10"));
    let vtk10 = s10.export_vtk().unwrap();
    assert!(vtk10.lines().any(|l| l.trim() == "24"));
}

#[test]
fn import_generated_stl_and_obj() {
    let (surf, _) = preset_surface(PresetKind::HollowCylinder);
    let stl = write_binary_stl(&surf);
    let mut s = Session::new();
    s.load_bytes(&stl, "cyl.stl").unwrap();
    let stats = s.generate(5.0, "TET4", 2, true).unwrap();
    assert_eq!(stats.inverted, 0);
    assert!(stats.elements > 10);

    let obj = write_obj(&surf);
    s.load_bytes(obj.as_bytes(), "cyl.obj").unwrap();
    let stats = s.generate(5.0, "TET4", 2, true).unwrap();
    assert_eq!(stats.inverted, 0);
}

#[test]
fn hollow_cylinder_hex8_and_hex20() {
    for order in ["HEX8", "HEX20"] {
        let s = mesh_preset("cylinder", 4.0, order);
        let stats = s.stats.as_ref().unwrap();
        println!(
            "cylinder {order}: nodes={} hexes={} dof={} vol={:.2} err={:.2}% min_sj={:.4} mean_sj={:.4} inv={} t={:.1}ms",
            stats.nodes,
            stats.elements,
            stats.dof,
            stats.mesh_volume_cm3,
            stats.volume_error_pct,
            stats.min_scaled_jacobian,
            stats.mean_quality,
            stats.inverted,
            stats.meshing_ms
        );
        assert!(stats.nodes > 20, "{order} nodes {}", stats.nodes);
        assert!(stats.elements > 10, "{order} hexes {}", stats.elements);
        assert_eq!(stats.dof, 3 * stats.nodes);
        assert_eq!(stats.inverted, 0, "{order} inverted");
        assert!(
            stats.min_scaled_jacobian > 0.0,
            "{order} min scaled jacobian {}",
            stats.min_scaled_jacobian
        );
        assert!(
            stats.volume_error_pct < 18.0,
            "{order} volume error {}",
            stats.volume_error_pct
        );
        assert!(stats.crown_nodes > 0, "{order} crown empty");
        assert!(stats.wrist_pin_nodes > 0, "{order} inner empty");
        let mesh = s.mesh.as_ref().unwrap();
        assert!(!mesh.hexes.is_empty());
        if order == "HEX20" {
            assert!(mesh.elements.iter().all(|e| e.len() == 20));
        } else {
            assert!(mesh.elements.iter().all(|e| e.len() == 8));
        }
    }
}

#[test]
fn default_piston_hex8_and_hex20() {
    for order in ["HEX8", "HEX20"] {
        let s = mesh_preset("piston", 5.0, order);
        let stats = s.stats.as_ref().unwrap();
        println!(
            "piston {order}: nodes={} hexes={} dof={} vol={:.2}cm3 vol_err={:.2}% min_sj={:.6} mean_sj={:.4} inv={} t={:.1}ms crown={} pin={} skirt={}",
            stats.nodes,
            stats.elements,
            stats.dof,
            stats.mesh_volume_cm3,
            stats.volume_error_pct,
            stats.min_scaled_jacobian,
            stats.mean_quality,
            stats.inverted,
            stats.meshing_ms,
            stats.crown_nodes,
            stats.wrist_pin_nodes,
            stats.skirt_nodes
        );
        assert!(stats.nodes > 40, "{order} too few nodes");
        assert!(stats.elements > 40, "{order} too few hexes");
        assert_eq!(stats.inverted, 0);
        assert!(stats.min_scaled_jacobian > 0.0, "{order} non-positive jacobian");
        assert!(
            stats.volume_error_pct < 25.0,
            "{order} piston volume error {}",
            stats.volume_error_pct
        );
        assert!(stats.crown_nodes > 0, "CROWN empty");
        assert!(stats.wrist_pin_nodes > 0, "WRIST_PIN empty");
        assert!(stats.skirt_nodes > 0, "SKIRT empty");
    }
}

#[test]
fn hex_exporters_have_valid_syntax() {
    let s = mesh_preset("cylinder", 5.0, "HEX8");
    let inp = s.export_inp().unwrap();
    assert!(inp.contains("*ELEMENT, TYPE=C3D8"));
    assert!(inp.contains("*NSET, NSET=CROWN"));
    let msh = s.export_msh().unwrap();
    assert!(msh.contains("$MeshFormat\n2.2 0 8"));
    assert!(msh.lines().any(|l| l.split_whitespace().nth(1) == Some("5")));
    let vtk = s.export_vtk().unwrap();
    assert!(vtk.lines().any(|l| l.trim() == "12"));
    let json = s.export_json().unwrap();
    let v: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(v["element_type"], "C3D8");
    assert_eq!(v["elements"][0].as_array().unwrap().len(), 8);

    let s20 = mesh_preset("cylinder", 5.0, "HEX20");
    let inp20 = s20.export_inp().unwrap();
    assert!(inp20.contains("*ELEMENT, TYPE=C3D20"));
    let msh20 = s20.export_msh().unwrap();
    assert!(msh20.lines().any(|l| l.split_whitespace().nth(1) == Some("17")));
    let vtk20 = s20.export_vtk().unwrap();
    assert!(vtk20.lines().any(|l| l.trim() == "25"));
    let json20 = s20.export_json().unwrap();
    let v20: serde_json::Value = serde_json::from_str(&json20).unwrap();
    assert_eq!(v20["element_type"], "C3D20");
    assert_eq!(v20["elements"][0].as_array().unwrap().len(), 20);
}

#[test]
fn cantilever_bracket_meshes() {
    let s = mesh_preset("bracket", 4.5, "TET4");
    let stats = s.stats.as_ref().unwrap();
    assert_eq!(stats.inverted, 0);
    assert!(stats.elements > 20);
    assert!(stats.volume_error_pct < 25.0);
}
