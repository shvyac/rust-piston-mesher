//! Volume mesh data structures.

use crate::math::Vec3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ElementOrder {
    Hex8,
    Hex20,
    Tet4,
    Tet10,
}

impl ElementOrder {
    pub fn parse(s: &str) -> Self {
        match s.to_ascii_uppercase().as_str() {
            "HEX20" | "C3D20" => Self::Hex20,
            "TET10" | "C3D10" => Self::Tet10,
            "TET4" | "C3D4" => Self::Tet4,
            "HEX8" | "C3D8" | "C3D8I" => Self::Hex8,
            _ => Self::Hex8,
        }
    }

    pub fn is_hex(self) -> bool {
        matches!(self, Self::Hex8 | Self::Hex20)
    }

    pub fn is_quadratic(self) -> bool {
        matches!(self, Self::Hex20 | Self::Tet10)
    }

    pub fn corners_per_cell(self) -> usize {
        if self.is_hex() {
            8
        } else {
            4
        }
    }

    pub fn nodes_per_element(self) -> usize {
        match self {
            Self::Hex8 => 8,
            Self::Hex20 => 20,
            Self::Tet4 => 4,
            Self::Tet10 => 10,
        }
    }

    pub fn calculix_type(self) -> &'static str {
        match self {
            Self::Hex8 => "C3D8",
            Self::Hex20 => "C3D20",
            Self::Tet4 => "C3D4",
            Self::Tet10 => "C3D10",
        }
    }

    pub fn gmsh_type(self) -> i32 {
        match self {
            Self::Hex8 => 5,
            Self::Hex20 => 17,
            Self::Tet4 => 4,
            Self::Tet10 => 11,
        }
    }

    pub fn vtk_type(self) -> i32 {
        match self {
            Self::Hex8 => 12,
            Self::Hex20 => 25,
            Self::Tet4 => 10,
            Self::Tet10 => 24,
        }
    }
}

#[derive(Clone, Debug)]
pub struct VolumeMesh {
    pub nodes: Vec<Vec3>,
    /// Corner connectivity, always 4 nodes per tet. Empty for hex meshes.
    pub tets: Vec<[u32; 4]>,
    /// Corner connectivity, 8 nodes per hex. Empty for tet meshes.
    pub hexes: Vec<[u32; 8]>,
    /// Full connectivity: 4/10 for tets, 8/20 for hexes.
    pub elements: Vec<Vec<u32>>,
    pub order: ElementOrder,
    pub boundary_nodes: Vec<bool>,
}

impl VolumeMesh {
    pub fn element_count(&self) -> usize {
        if self.order.is_hex() {
            self.hexes.len()
        } else {
            self.tets.len()
        }
    }
}

impl VolumeMesh {
    pub fn tet_nodes(&self, t: usize) -> [Vec3; 4] {
        let e = self.tets[t];
        [
            self.nodes[e[0] as usize],
            self.nodes[e[1] as usize],
            self.nodes[e[2] as usize],
            self.nodes[e[3] as usize],
        ]
    }
}

pub const TET_FACES: [[usize; 3]; 4] = [[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]];
pub const TET_EDGES: [[usize; 2]; 6] = [[0, 1], [1, 2], [2, 0], [0, 3], [1, 3], [2, 3]];

/// CalculiX / Gmsh / VTK TET10 mid-edge order: 12, 23, 31, 14, 24, 34.
pub const TET10_MIDS: [[usize; 2]; 6] = [[0, 1], [1, 2], [2, 0], [0, 3], [1, 3], [2, 3]];

/// Hex faces with outward winding for a positive Abaqus/VTK hex.
pub const HEX_FACES: [[usize; 4]; 6] = [
    [0, 3, 2, 1],
    [4, 5, 6, 7],
    [0, 1, 5, 4],
    [1, 2, 6, 5],
    [2, 3, 7, 6],
    [3, 0, 4, 7],
];

/// Abaqus / CalculiX / VTK HEX20 mid-edge order.
pub const HEX20_MIDS: [[usize; 2]; 12] = [
    [0, 1],
    [1, 2],
    [2, 3],
    [3, 0],
    [4, 5],
    [5, 6],
    [6, 7],
    [7, 4],
    [0, 4],
    [1, 5],
    [2, 6],
    [3, 7],
];

/// Map Abaqus/VTK HEX20 connectivity into Gmsh type-17 order.
pub const HEX20_ABAQUS_TO_GMSH: [usize; 20] = [
    0, 1, 2, 3, 4, 5, 6, 7, 8, 11, 16, 9, 17, 10, 18, 19, 12, 15, 13, 14,
];
