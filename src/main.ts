import init, { MesherEngine } from "./wasm/piston_mesher_core.js";
import { Viewport, type DisplayMode } from "./viewport";

type Stats = {
  nodes: number;
  elements: number;
  dof: number;
  meshing_ms: number;
  mesh_volume_cm3: number;
  volume_error_pct: number;
  min_quality: number;
  mean_quality: number;
  inverted: number;
  histogram: number[];
  crown_nodes: number;
  wrist_pin_nodes: number;
  skirt_nodes: number;
  element_order: string;
  source: string;
};

const canvas = document.querySelector<HTMLCanvasElement>("#viewport")!;
const view = new Viewport(canvas);
const statusEl = document.querySelector("#status")!;
const progressEl = document.querySelector("#progress")!;

let engine: MesherEngine | null = null;
let order = "HEX8";
let mode: DisplayMode = "surface";

function $(id: string) {
  return document.getElementById(id)!;
}

function setStatus(text: string) {
  statusEl.textContent = text;
}

async function boot() {
  await init();
  engine = new MesherEngine();
  $("source").textContent = engine.source_name();
  bindUi();
  await generate();
}

function bindUi() {
  $("preset").addEventListener("change", async (e) => {
    const name = (e.target as HTMLSelectElement).value;
    engine!.load_preset(name);
    $("source").textContent = engine!.source_name();
    await generate();
  });

  const file = $("file") as HTMLInputElement;
  file.addEventListener("change", async () => {
    if (file.files?.[0]) await loadFile(file.files[0]);
  });
  const drop = $("drop");
  drop.addEventListener("dragover", (e) => {
    e.preventDefault();
    drop.classList.add("hot");
  });
  drop.addEventListener("dragleave", () => drop.classList.remove("hot"));
  drop.addEventListener("drop", async (e) => {
    e.preventDefault();
    drop.classList.remove("hot");
    const f = e.dataTransfer?.files?.[0];
    if (f) await loadFile(f);
  });

  const h = $("h") as HTMLInputElement;
  h.addEventListener("input", () => {
    $("h-val").textContent = `${Number(h.value).toFixed(1)} mm`;
  });
  const smooth = $("smooth") as HTMLInputElement;
  smooth.addEventListener("input", () => {
    $("smooth-val").textContent = smooth.value;
  });

  $("order").querySelectorAll("button").forEach((btn) => {
    btn.addEventListener("click", () => {
      $("order").querySelectorAll("button").forEach((b) => b.classList.remove("active"));
      btn.classList.add("active");
      order = (btn as HTMLButtonElement).dataset.order || "HEX8";
    });
  });

  $("generate").addEventListener("click", () => generate());

  for (const id of ["tol-crown", "tol-pin", "tol-skirt"]) {
    $(id).addEventListener("input", () => {
      $(`${id}-val`).textContent = `${Number(($(id) as HTMLInputElement).value).toFixed(1)} mm`;
    });
    $(id).addEventListener("change", () => refreshSets());
  }
  for (const id of ["show-crown", "show-pin", "show-skirt"]) {
    $(id).addEventListener("change", syncNodeVisibility);
  }

  $("modes").querySelectorAll("button").forEach((btn) => {
    btn.addEventListener("click", () => {
      $("modes").querySelectorAll("button").forEach((b) => b.classList.remove("active"));
      btn.classList.add("active");
      mode = ((btn as HTMLButtonElement).dataset.mode || "surface") as DisplayMode;
      $("clipbar").classList.toggle("hidden", mode !== "cutaway" && mode !== "quality");
      if (mode === "cutaway" && Number(($("clip") as HTMLInputElement).value) >= 99) {
        ($("clip") as HTMLInputElement).value = "55";
      }
      view.setMode(mode);
      applyClip();
    });
  });
  $("views").querySelectorAll("button").forEach((btn) => {
    btn.addEventListener("click", () => view.setView((btn as HTMLButtonElement).dataset.view || "iso"));
  });
  $("clip-axis").querySelectorAll("button").forEach((btn) => {
    btn.addEventListener("click", () => {
      $("clip-axis").querySelectorAll("button").forEach((b) => b.classList.remove("active"));
      btn.classList.add("active");
      applyClip();
    });
  });
  $("clip").addEventListener("input", applyClip);

  document.querySelectorAll<HTMLButtonElement>("[data-export]").forEach((btn) => {
    btn.addEventListener("click", () => download(btn.dataset.export || "inp"));
  });
}

async function loadFile(file: File) {
  const buf = new Uint8Array(await file.arrayBuffer());
  engine!.load_bytes(buf, file.name);
  $("source").textContent = engine!.source_name();
  await generate();
}

async function generate() {
  if (!engine) return;
  const h = Number(($("h") as HTMLInputElement).value);
  const smooth = Number(($("smooth") as HTMLInputElement).value);
  const snap = ($("snap") as HTMLInputElement).checked;
  setStatus(`Meshing ${order} at h = ${h.toFixed(1)} mm…`);
  progressEl.textContent = "Building volume mesh…";
  $("generate").setAttribute("disabled", "true");
  await new Promise((r) => setTimeout(r, 30));
  try {
    const t0 = performance.now();
    const stats = JSON.parse(engine.generate(h, order, smooth, snap)) as Stats;
    refreshSets(false);
    pushView();
    updateHud(stats);
    const wall = performance.now() - t0;
    progressEl.textContent = `${stats.element_order} ready in ${stats.meshing_ms.toFixed(0)} ms`;
    const kind = stats.element_order.startsWith("C3D8") || stats.element_order.startsWith("C3D20") ? "hexes" : "tets";
    setStatus(`${stats.source} · ${stats.nodes} nodes · ${stats.elements} ${kind} · ${wall.toFixed(0)} ms`);
  } catch (err) {
    const msg = err instanceof Error ? err.message : String(err);
    progressEl.textContent = msg;
    setStatus("Meshing failed");
    console.error(err);
  } finally {
    $("generate").removeAttribute("disabled");
  }
}

function refreshSets(updateView = true) {
  if (!engine) return;
  const stats = JSON.parse(
    engine.update_node_sets(
      Number(($("tol-crown") as HTMLInputElement).value),
      Number(($("tol-pin") as HTMLInputElement).value),
      Number(($("tol-skirt") as HTMLInputElement).value),
    ),
  ) as Stats;
  $("n-crown").textContent = String(stats.crown_nodes);
  $("n-pin").textContent = String(stats.wrist_pin_nodes);
  $("n-skirt").textContent = String(stats.skirt_nodes);
  if (updateView) pushView();
}

function pushView() {
  if (!engine) return;
  view.setData({
    positions: engine.positions(),
    tets: engine.cell_corners(),
    cornersPerCell: engine.corners_per_cell(),
    quality: engine.quality_values(),
    cadPositions: engine.cad_positions(),
    cadIndices: engine.cad_indices(),
    crown: engine.crown_ids(),
    pin: engine.wrist_ids(),
    skirt: engine.skirt_ids(),
  });
  view.setMode(mode);
  syncNodeVisibility();
  applyClip();
}

function syncNodeVisibility() {
  view.setNodeSets(
    ($("show-crown") as HTMLInputElement).checked,
    ($("show-pin") as HTMLInputElement).checked,
    ($("show-skirt") as HTMLInputElement).checked,
  );
}

function applyClip() {
  const axisBtn = $("clip-axis").querySelector("button.active") as HTMLButtonElement | null;
  const axis = Number(axisBtn?.dataset.axis || 0);
  const t = Number(($("clip") as HTMLInputElement).value) / 100;
  view.setClip(axis, t);
}

function updateHud(stats: Stats) {
  $("hud-nodes").textContent = String(stats.nodes);
  $("hud-elems").textContent = String(stats.elements);
  $("hud-dof").textContent = String(stats.dof);
  $("hud-vol").textContent = `${stats.mesh_volume_cm3.toFixed(2)} cm³`;
  $("hud-err").textContent = `${stats.volume_error_pct.toFixed(2)} %`;
  const hex = stats.element_order.startsWith("C3D8") || stats.element_order.startsWith("C3D20");
  $("hud-q-label").textContent = hex ? "Min / mean SJ" : "Min / mean q";
  $("hud-q").textContent = `${stats.min_quality.toFixed(3)} / ${stats.mean_quality.toFixed(3)}`;
  $("hud-inv").textContent = String(stats.inverted);
  $("hud-ms").textContent = `${stats.meshing_ms.toFixed(0)} ms`;
  $("n-crown").textContent = String(stats.crown_nodes);
  $("n-pin").textContent = String(stats.wrist_pin_nodes);
  $("n-skirt").textContent = String(stats.skirt_nodes);
  const hist = $("hist");
  hist.innerHTML = "";
  const max = Math.max(1, ...stats.histogram);
  stats.histogram.forEach((v, i) => {
    const bar = document.createElement("i");
    bar.style.height = `${Math.max(2, (v / max) * 42)}px`;
    const t = i / 9;
    bar.style.background = t < 0.45 ? "#e25b4c" : t < 0.7 ? "#d7a441" : "#3dbe8c";
    bar.title = `${(i / 10).toFixed(1)}–${((i + 1) / 10).toFixed(1)}: ${v}`;
    hist.appendChild(bar);
  });
}

function download(kind: string) {
  if (!engine) return;
  const map: Record<string, { text: string; name: string; mime: string }> = {
    inp: { text: engine.export_inp(), name: "piston_mesh.inp", mime: "text/plain" },
    msh: { text: engine.export_msh(), name: "piston_mesh.msh", mime: "text/plain" },
    vtk: { text: engine.export_vtk(), name: "piston_mesh.vtk", mime: "text/plain" },
    json: { text: engine.export_json(), name: "piston_mesh.json", mime: "application/json" },
  };
  const item = map[kind];
  const blob = new Blob([item.text], { type: item.mime });
  const a = document.createElement("a");
  a.href = URL.createObjectURL(blob);
  a.download = item.name;
  a.click();
  URL.revokeObjectURL(a.href);
  setStatus(`Downloaded ${item.name}`);
}

boot().catch((err) => {
  console.error(err);
  setStatus(`Startup failed: ${err}`);
});
