//! FE / MBD exporters: CalculiX, Gmsh, VTK, JSON.

use crate::mesh::VolumeMesh;
use crate::nodesets::NodeSets;
use crate::quality::QualitySummary;
use serde::Serialize;

pub const MATERIAL_NAME: &str = "ALSI_PISTON";
pub const DENSITY_KG_M3: f64 = 2700.0;
pub const YOUNG_MPA: f64 = 72000.0;
pub const POISSON: f64 = 0.33;

pub fn export_calculix(mesh: &VolumeMesh, sets: &NodeSets) -> String {
    let mut s = String::new();
    s.push_str("** piston-mesher CalculiX / Abaqus deck\n");
    s.push_str("** units: mm, N, MPa, tonne\n");
    s.push_str("*HEADING\n");
    s.push_str("Piston volumetric mesh\n");
    s.push_str("*NODE\n");
    for (i, p) in mesh.nodes.iter().enumerate() {
        s.push_str(&format!(
            "{}, {:.9}, {:.9}, {:.9}\n",
            i + 1,
            p.x,
            p.y,
            p.z
        ));
    }
    s.push_str(&format!(
        "*ELEMENT, TYPE={}, ELSET=EALL\n",
        mesh.order.calculix_type()
    ));
    for (i, e) in mesh.elements.iter().enumerate() {
        let ids: Vec<u32> = e.iter().map(|n| n + 1).collect();
        if ids.len() > 15 {
            s.push_str(&format!("{}", i + 1));
            for n in &ids[..15] {
                s.push_str(&format!(", {n}"));
            }
            s.push_str(",\n");
            for (k, n) in ids[15..].iter().enumerate() {
                if k > 0 {
                    s.push_str(", ");
                }
                s.push_str(&n.to_string());
            }
            s.push('\n');
        } else {
            s.push_str(&format!("{}", i + 1));
            for n in ids {
                s.push_str(&format!(", {n}"));
            }
            s.push('\n');
        }
    }
    write_nset(&mut s, "CROWN", &sets.crown);
    write_nset(&mut s, "WRIST_PIN", &sets.wrist_pin);
    write_nset(&mut s, "SKIRT", &sets.skirt);
    s.push_str("*MATERIAL, NAME=ALSI_PISTON\n");
    s.push_str("*ELASTIC\n");
    s.push_str(&format!("{YOUNG_MPA:.1}, {POISSON:.3}\n"));
    s.push_str("*DENSITY\n");
    s.push_str("2.700e-9\n");
    s.push_str("*SOLID SECTION, ELSET=EALL, MATERIAL=ALSI_PISTON\n");
    s.push_str("*STEP\n");
    s.push_str("*STATIC\n");
    s.push_str("*END STEP\n");
    s
}

fn write_nset(s: &mut String, name: &str, ids: &[u32]) {
    s.push_str(&format!("*NSET, NSET={name}\n"));
    if ids.is_empty() {
        s.push_str("** empty\n");
        return;
    }
    for (k, id) in ids.iter().enumerate() {
        if k > 0 && k % 10 == 0 {
            s.push('\n');
        } else if k > 0 {
            s.push_str(", ");
        }
        s.push_str(&(id + 1).to_string());
    }
    s.push('\n');
}

pub fn export_gmsh(mesh: &VolumeMesh, sets: &NodeSets) -> String {
    let mut s = String::new();
    s.push_str("$MeshFormat\n2.2 0 8\n$EndMeshFormat\n");
    s.push_str("$PhysicalNames\n");
    s.push_str("5\n");
    s.push_str("3 1 \"PISTON\"\n");
    s.push_str("0 2 \"CROWN\"\n");
    s.push_str("0 3 \"WRIST_PIN\"\n");
    s.push_str("0 4 \"SKIRT\"\n");
    s.push_str("2 5 \"SURFACE\"\n");
    s.push_str("$EndPhysicalNames\n");
    s.push_str("$Nodes\n");
    s.push_str(&format!("{}\n", mesh.nodes.len()));
    for (i, p) in mesh.nodes.iter().enumerate() {
        s.push_str(&format!("{} {:.9} {:.9} {:.9}\n", i + 1, p.x, p.y, p.z));
    }
    s.push_str("$EndNodes\n");

    let surf_tris = if mesh.order.is_hex() {
        Vec::new()
    } else {
        crate::mesher::extract_boundary_triangles(mesh)
    };
    let surf_quads = if mesh.order.is_hex() {
        crate::hexmesh::extract_boundary_quads(mesh)
    } else {
        Vec::new()
    };
    let n_elem = mesh.elements.len()
        + surf_tris.len()
        + surf_quads.len()
        + sets.crown.len()
        + sets.wrist_pin.len()
        + sets.skirt.len();
    s.push_str("$Elements\n");
    s.push_str(&format!("{n_elem}\n"));
    let mut eid = 1usize;
    let gtype = mesh.order.gmsh_type();
    for e in &mesh.elements {
        s.push_str(&format!("{eid} {gtype} 2 1 1"));
        if mesh.order == crate::mesh::ElementOrder::Hex20 && e.len() == 20 {
            for &idx in &crate::mesh::HEX20_ABAQUS_TO_GMSH {
                s.push_str(&format!(" {}", e[idx] + 1));
            }
        } else {
            for n in e {
                s.push_str(&format!(" {}", n + 1));
            }
        }
        s.push('\n');
        eid += 1;
    }
    for f in &surf_tris {
        s.push_str(&format!(
            "{eid} 2 2 5 5 {} {} {}\n",
            f[0] + 1,
            f[1] + 1,
            f[2] + 1
        ));
        eid += 1;
    }
    for q in &surf_quads {
        s.push_str(&format!(
            "{eid} 3 2 5 5 {} {} {} {}\n",
            q[0] + 1,
            q[1] + 1,
            q[2] + 1,
            q[3] + 1
        ));
        eid += 1;
    }
    for id in &sets.crown {
        s.push_str(&format!("{eid} 15 2 2 2 {}\n", id + 1));
        eid += 1;
    }
    for id in &sets.wrist_pin {
        s.push_str(&format!("{eid} 15 2 3 3 {}\n", id + 1));
        eid += 1;
    }
    for id in &sets.skirt {
        s.push_str(&format!("{eid} 15 2 4 4 {}\n", id + 1));
        eid += 1;
    }
    s.push_str("$EndElements\n");
    s
}

pub fn export_vtk(mesh: &VolumeMesh, quality: &[f64]) -> String {
    let mut s = String::new();
    s.push_str("# vtk DataFile Version 3.0\n");
    s.push_str("piston-mesher unstructured grid\n");
    s.push_str("ASCII\n");
    s.push_str("DATASET UNSTRUCTURED_GRID\n");
    s.push_str(&format!("POINTS {} float\n", mesh.nodes.len()));
    for p in &mesh.nodes {
        s.push_str(&format!("{:.9} {:.9} {:.9}\n", p.x, p.y, p.z));
    }
    let npe = mesh.order.nodes_per_element();
    let cells_size = mesh.elements.len() * (npe + 1);
    s.push_str(&format!("CELLS {} {}\n", mesh.elements.len(), cells_size));
    for e in &mesh.elements {
        s.push_str(&format!("{}", e.len()));
        for n in e {
            s.push_str(&format!(" {n}"));
        }
        s.push('\n');
    }
    s.push_str(&format!("CELL_TYPES {}\n", mesh.elements.len()));
    let vt = mesh.order.vtk_type();
    for _ in &mesh.elements {
        s.push_str(&format!("{vt}\n"));
    }
    s.push_str(&format!("CELL_DATA {}\n", mesh.elements.len()));
    s.push_str("SCALARS quality float 1\n");
    s.push_str("LOOKUP_TABLE default\n");
    for i in 0..mesh.elements.len() {
        let q = quality.get(i).copied().unwrap_or(0.0);
        s.push_str(&format!("{q:.6}\n"));
    }
    s
}

#[derive(Serialize)]
struct JsonExport<'a> {
    format: &'static str,
    units: &'static str,
    element_order: u8,
    element_type: &'static str,
    nodes: Vec<[f64; 3]>,
    elements: &'a [Vec<u32>],
    node_sets: JsonSets<'a>,
    material: JsonMaterial,
    quality: &'a QualitySummary,
}

#[derive(Serialize)]
struct JsonSets<'a> {
    #[serde(rename = "CROWN")]
    crown: &'a [u32],
    #[serde(rename = "WRIST_PIN")]
    wrist_pin: &'a [u32],
    #[serde(rename = "SKIRT")]
    skirt: &'a [u32],
}

#[derive(Serialize)]
struct JsonMaterial {
    name: &'static str,
    young_modulus_mpa: f64,
    poisson: f64,
    density_kg_m3: f64,
}

pub fn export_json(mesh: &VolumeMesh, sets: &NodeSets, quality: &QualitySummary) -> String {
    let payload = JsonExport {
        format: "piston-mesher-fe-mbd",
        units: "mm",
        element_order: if mesh.order.is_quadratic() { 2 } else { 1 },
        element_type: mesh.order.calculix_type(),
        nodes: mesh.nodes.iter().map(|p| [p.x, p.y, p.z]).collect(),
        elements: &mesh.elements,
        node_sets: JsonSets {
            crown: &sets.crown,
            wrist_pin: &sets.wrist_pin,
            skirt: &sets.skirt,
        },
        material: JsonMaterial {
            name: MATERIAL_NAME,
            young_modulus_mpa: YOUNG_MPA,
            poisson: POISSON,
            density_kg_m3: DENSITY_KG_M3,
        },
        quality,
    };
    serde_json::to_string_pretty(&payload).unwrap_or_else(|_| "{}".into())
}
