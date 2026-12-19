use crate::engine::Session;
use wasm_bindgen::prelude::*;

#[wasm_bindgen]
pub struct MesherEngine {
    inner: Session,
}

#[wasm_bindgen]
impl MesherEngine {
    #[wasm_bindgen(constructor)]
    pub fn new() -> Self {
        console_error_panic_hook::set_once();
        Self {
            inner: Session::new(),
        }
    }

    pub fn load_preset(&mut self, name: &str) -> Result<(), JsValue> {
        self.inner
            .load_preset(name)
            .map_err(|e| JsValue::from_str(&e))
    }

    pub fn load_bytes(&mut self, data: &[u8], filename: &str) -> Result<(), JsValue> {
        self.inner
            .load_bytes(data, filename)
            .map_err(|e| JsValue::from_str(&e))
    }

    pub fn generate(
        &mut self,
        h: f64,
        order: &str,
        smoothing: usize,
        snap: bool,
    ) -> Result<String, JsValue> {
        let stats = self
            .inner
            .generate(h, order, smoothing, snap)
            .map_err(|e| JsValue::from_str(&e))?;
        serde_json::to_string(&stats).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    pub fn update_node_sets(&mut self, crown: f64, pin: f64, skirt: f64) -> Result<String, JsValue> {
        let stats = self
            .inner
            .update_node_sets(crown, pin, skirt)
            .map_err(|e| JsValue::from_str(&e))?;
        serde_json::to_string(&stats).map_err(|e| JsValue::from_str(&e.to_string()))
    }

    pub fn stats_json(&self) -> String {
        self.inner
            .stats
            .as_ref()
            .and_then(|s| serde_json::to_string(s).ok())
            .unwrap_or_else(|| "{}".into())
    }

    pub fn export_inp(&self) -> Result<String, JsValue> {
        self.inner.export_inp().map_err(|e| JsValue::from_str(&e))
    }
    pub fn export_msh(&self) -> Result<String, JsValue> {
        self.inner.export_msh().map_err(|e| JsValue::from_str(&e))
    }
    pub fn export_vtk(&self) -> Result<String, JsValue> {
        self.inner.export_vtk().map_err(|e| JsValue::from_str(&e))
    }
    pub fn export_json(&self) -> Result<String, JsValue> {
        self.inner.export_json().map_err(|e| JsValue::from_str(&e))
    }

    pub fn cad_positions(&self) -> Vec<f32> {
        self.inner.cad_positions()
    }
    pub fn cad_indices(&self) -> Vec<u32> {
        self.inner.cad_indices()
    }
    pub fn positions(&self) -> Vec<f32> {
        self.inner.positions()
    }
    pub fn tet_corners(&self) -> Vec<u32> {
        self.inner.tet_corners()
    }
    pub fn cell_corners(&self) -> Vec<u32> {
        self.inner.cell_corners()
    }
    pub fn corners_per_cell(&self) -> u32 {
        self.inner.corners_per_cell()
    }
    pub fn surface_indices(&self) -> Vec<u32> {
        self.inner.surface_indices()
    }
    pub fn quality_values(&self) -> Vec<f32> {
        self.inner.quality_values()
    }
    pub fn crown_ids(&self) -> Vec<u32> {
        self.inner.crown_ids()
    }
    pub fn wrist_ids(&self) -> Vec<u32> {
        self.inner.wrist_ids()
    }
    pub fn skirt_ids(&self) -> Vec<u32> {
        self.inner.skirt_ids()
    }
    pub fn source_name(&self) -> String {
        self.inner.source.clone()
    }
}

impl Default for MesherEngine {
    fn default() -> Self {
        Self::new()
    }
}
