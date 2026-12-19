//! Wavefront OBJ surface parser (triangles and convex polygons).

use crate::math::Vec3;
use crate::surface::SurfaceMesh;

pub fn parse_obj(data: &[u8]) -> Result<SurfaceMesh, String> {
    let text = std::str::from_utf8(data).map_err(|_| "OBJ is not valid UTF-8")?;
    let mut verts: Vec<Vec3> = Vec::new();
    let mut tris: Vec<[u32; 3]> = Vec::new();

    for raw in text.lines() {
        let line = raw.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let mut it = line.split_whitespace();
        match it.next() {
            Some("v") => {
                let x = parse_f64(it.next())?;
                let y = parse_f64(it.next())?;
                let z = parse_f64(it.next())?;
                verts.push(Vec3::new(x, y, z));
            }
            Some("f") => {
                let mut ids = Vec::new();
                for tok in it {
                    let raw_idx = tok.split('/').next().unwrap_or("");
                    let idx: i64 = raw_idx
                        .parse()
                        .map_err(|_| format!("Invalid OBJ face index '{tok}'"))?;
                    let resolved = if idx < 0 {
                        verts.len() as i64 + idx
                    } else {
                        idx - 1
                    };
                    if resolved < 0 || resolved as usize >= verts.len() {
                        return Err(format!("OBJ face index {idx} is out of range"));
                    }
                    ids.push(resolved as u32);
                }
                if ids.len() < 3 {
                    continue;
                }
                for k in 1..ids.len() - 1 {
                    tris.push([ids[0], ids[k], ids[k + 1]]);
                }
            }
            _ => {}
        }
    }
    if verts.is_empty() || tris.is_empty() {
        return Err("OBJ contained no triangle faces".into());
    }
    Ok(SurfaceMesh::new(verts, tris))
}

pub fn write_obj(mesh: &SurfaceMesh) -> String {
    let mut s = String::from("# piston-mesher OBJ\n");
    for p in &mesh.vertices {
        s.push_str(&format!("v {:.9} {:.9} {:.9}\n", p.x, p.y, p.z));
    }
    for t in &mesh.triangles {
        s.push_str(&format!("f {} {} {}\n", t[0] + 1, t[1] + 1, t[2] + 1));
    }
    s
}

fn parse_f64(tok: Option<&str>) -> Result<f64, String> {
    tok.ok_or_else(|| "Unexpected end of OBJ vertex".to_string())?
        .parse::<f64>()
        .map_err(|_| "Invalid OBJ coordinate".to_string())
}
