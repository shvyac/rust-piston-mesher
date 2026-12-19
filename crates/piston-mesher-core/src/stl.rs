//! Binary and ASCII STL parsers.

use crate::math::Vec3;
use crate::surface::SurfaceMesh;

pub fn parse_stl(data: &[u8]) -> Result<SurfaceMesh, String> {
    if data.len() < 15 {
        return Err("STL file is too small".into());
    }
    if looks_like_ascii(data) {
        parse_ascii(data)
    } else {
        parse_binary(data)
    }
}

fn looks_like_ascii(data: &[u8]) -> bool {
    let head = String::from_utf8_lossy(&data[..data.len().min(512)]).to_ascii_lowercase();
    if !head.contains("solid") {
        return false;
    }
    // Binary STLs can also start with "solid". Prefer ASCII only when facet keywords appear.
    let sample = String::from_utf8_lossy(&data[..data.len().min(2048)]).to_ascii_lowercase();
    sample.contains("facet") || sample.contains("vertex")
}

fn parse_ascii(data: &[u8]) -> Result<SurfaceMesh, String> {
    let text = std::str::from_utf8(data).map_err(|_| "ASCII STL is not valid UTF-8")?;
    let mut verts = Vec::new();
    let mut tris = Vec::new();
    let mut facet: Vec<Vec3> = Vec::new();
    for raw in text.lines() {
        let line = raw.trim();
        let lower = line.to_ascii_lowercase();
        if lower.starts_with("vertex") {
            let mut it = line.split_whitespace();
            it.next();
            let x = parse_f64(it.next())?;
            let y = parse_f64(it.next())?;
            let z = parse_f64(it.next())?;
            facet.push(Vec3::new(x, y, z));
        } else if lower.starts_with("endfacet") {
            if facet.len() >= 3 {
                let base = verts.len() as u32;
                verts.push(facet[0]);
                verts.push(facet[1]);
                verts.push(facet[2]);
                tris.push([base, base + 1, base + 2]);
            }
            facet.clear();
        }
    }
    if tris.is_empty() {
        return Err("ASCII STL contained no triangles".into());
    }
    Ok(SurfaceMesh::new(verts, tris))
}

fn parse_binary(data: &[u8]) -> Result<SurfaceMesh, String> {
    if data.len() < 84 {
        return Err("Binary STL is truncated".into());
    }
    let count = u32::from_le_bytes(data[80..84].try_into().unwrap()) as usize;
    let expected = 84 + count * 50;
    if data.len() < expected {
        return Err(format!(
            "Binary STL truncated: expected {expected} bytes, got {}",
            data.len()
        ));
    }
    let mut verts = Vec::with_capacity(count * 3);
    let mut tris = Vec::with_capacity(count);
    for i in 0..count {
        let off = 84 + i * 50;
        let mut pts = [Vec3::ZERO; 3];
        for (v, pt) in pts.iter_mut().enumerate() {
            let p = off + 12 + v * 12;
            *pt = Vec3::new(
                f32::from_le_bytes(data[p..p + 4].try_into().unwrap()) as f64,
                f32::from_le_bytes(data[p + 4..p + 8].try_into().unwrap()) as f64,
                f32::from_le_bytes(data[p + 8..p + 12].try_into().unwrap()) as f64,
            );
        }
        let base = verts.len() as u32;
        verts.extend_from_slice(&pts);
        tris.push([base, base + 1, base + 2]);
    }
    if tris.is_empty() {
        return Err("Binary STL contained no triangles".into());
    }
    Ok(SurfaceMesh::new(verts, tris))
}

fn parse_f64(tok: Option<&str>) -> Result<f64, String> {
    tok.ok_or_else(|| "Unexpected end of STL vertex".to_string())?
        .parse::<f64>()
        .map_err(|_| "Invalid STL coordinate".to_string())
}

pub fn write_binary_stl(mesh: &SurfaceMesh) -> Vec<u8> {
    let mut out = vec![0u8; 80];
    let header = b"piston-mesher binary STL";
    out[..header.len()].copy_from_slice(header);
    out.extend_from_slice(&(mesh.triangles.len() as u32).to_le_bytes());
    for t in &mesh.triangles {
        let a = mesh.vertices[t[0] as usize];
        let b = mesh.vertices[t[1] as usize];
        let c = mesh.vertices[t[2] as usize];
        let n = (b - a).cross(c - a).normalized();
        for v in [n, a, b, c] {
            out.extend_from_slice(&(v.x as f32).to_le_bytes());
            out.extend_from_slice(&(v.y as f32).to_le_bytes());
            out.extend_from_slice(&(v.z as f32).to_le_bytes());
        }
        out.extend_from_slice(&0u16.to_le_bytes());
    }
    out
}
