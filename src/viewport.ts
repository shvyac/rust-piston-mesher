import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

export type DisplayMode = "surface" | "cutaway" | "quality" | "cad";

export interface MeshViewData {
  positions: Float32Array;
  tets: Uint32Array;
  cornersPerCell: number;
  quality: Float32Array;
  cadPositions: Float32Array;
  cadIndices: Uint32Array;
  crown: Uint32Array;
  pin: Uint32Array;
  skirt: Uint32Array;
}

const TET_FACES = [
  [0, 2, 1],
  [0, 1, 3],
  [1, 2, 3],
  [2, 0, 3],
];

export class Viewport {
  private renderer: THREE.WebGLRenderer;
  private scene = new THREE.Scene();
  private camera: THREE.PerspectiveCamera;
  private controls: OrbitControls;
  private root = new THREE.Group();
  private data: MeshViewData | null = null;
  private mode: DisplayMode = "surface";
  private clipAxis = 0;
  private clipT = 0.52;
  private showCrown = true;
  private showPin = true;
  private showSkirt = true;
  private bounds = new THREE.Box3();

  constructor(private canvas: HTMLCanvasElement) {
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.camera = new THREE.PerspectiveCamera(42, 1, 0.1, 5000);
    this.camera.up.set(0, 0, 1);
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = true;
    this.scene.add(new THREE.AmbientLight(0xffffff, 0.55));
    const key = new THREE.DirectionalLight(0xfff2d6, 1.05);
    key.position.set(80, -60, 120);
    this.scene.add(key);
    const fill = new THREE.DirectionalLight(0x8fb7c9, 0.35);
    fill.position.set(-70, 40, 30);
    this.scene.add(fill);
    this.scene.add(this.root);
    const grid = new THREE.GridHelper(180, 18, 0x31404a, 0x1c262d);
    grid.rotation.x = Math.PI / 2;
    grid.position.z = -2;
    this.scene.add(grid);
    window.addEventListener("resize", () => this.resize());
    this.resize();
    this.animate();
  }

  setData(data: MeshViewData) {
    this.data = data;
    this.bounds = boundsOf(data.positions);
    this.rebuild();
    this.setView("iso");
  }

  setMode(mode: DisplayMode) {
    this.mode = mode;
    this.rebuild();
  }

  setClip(axis: number, t: number) {
    this.clipAxis = axis;
    this.clipT = t;
    if (this.mode === "cutaway" || this.mode === "quality") this.rebuild();
  }

  setNodeSets(crown: boolean, pin: boolean, skirt: boolean) {
    this.showCrown = crown;
    this.showPin = pin;
    this.showSkirt = skirt;
    this.rebuild();
  }

  setView(name: string) {
    const c = this.bounds.getCenter(new THREE.Vector3());
    const size = this.bounds.getSize(new THREE.Vector3()).length() || 80;
    const d = size * 1.35;
    const pos = c.clone();
    if (name === "front") pos.add(new THREE.Vector3(0, -d, 0));
    else if (name === "side") pos.add(new THREE.Vector3(d, 0, 0));
    else if (name === "top") pos.add(new THREE.Vector3(0, 0, d));
    else if (name === "bottom") pos.add(new THREE.Vector3(0, 0, -d));
    else pos.add(new THREE.Vector3(d * 0.72, -d * 0.78, d * 0.55));
    this.camera.position.copy(pos);
    this.controls.target.copy(c);
    this.controls.update();
  }

  private rebuild() {
    while (this.root.children.length) {
      const obj = this.root.children.pop()!;
      this.root.remove(obj);
      dispose(obj);
    }
    if (!this.data) return;
    const { positions, tets, quality, cornersPerCell } = this.data;
    const heat = this.mode === "quality";
    const clip = this.mode === "cutaway" || this.mode === "quality" ? this.clipPlane() : null;
    const faceList = exposedFaces(positions, tets, cornersPerCell || 4, clip);

    const geom = new THREE.BufferGeometry();
    const verts: number[] = [];
    const colors: number[] = [];
    const edgeVerts: number[] = [];
    for (const f of faceList) {
      const q = quality[f.cell] ?? 0.5;
      const col = heat ? qualityColor(q) : new THREE.Color(0x8aa0ad);
      const ring = f.nodes;
      const tris = ring.length === 4 ? [[0, 1, 2], [0, 2, 3]] : [[0, 1, 2]];
      for (const tri of tris) {
        for (const k of tri) {
          const idx = ring[k];
          verts.push(positions[idx * 3], positions[idx * 3 + 1], positions[idx * 3 + 2]);
          colors.push(col.r, col.g, col.b);
        }
      }
      for (let e = 0; e < ring.length; e++) {
        pushEdge(edgeVerts, positions, ring[e], ring[(e + 1) % ring.length]);
      }
    }
    geom.setAttribute("position", new THREE.Float32BufferAttribute(verts, 3));
    geom.setAttribute("color", new THREE.Float32BufferAttribute(colors, 3));
    geom.computeVertexNormals();
    const mat = new THREE.MeshLambertMaterial({
      vertexColors: true,
      side: THREE.DoubleSide,
      flatShading: true,
    });
    this.root.add(new THREE.Mesh(geom, mat));

    const edgeGeom = new THREE.BufferGeometry();
    edgeGeom.setAttribute("position", new THREE.Float32BufferAttribute(edgeVerts, 3));
    this.root.add(new THREE.LineSegments(edgeGeom, new THREE.LineBasicMaterial({ color: 0x10161b })));

    if (this.mode === "cad") {
      const cad = new THREE.BufferGeometry();
      cad.setAttribute("position", new THREE.BufferAttribute(this.data.cadPositions, 3));
      cad.setIndex(new THREE.BufferAttribute(this.data.cadIndices, 1));
      cad.computeVertexNormals();
      this.root.add(
        new THREE.Mesh(
          cad,
          new THREE.MeshLambertMaterial({
            color: 0xd7a441,
            transparent: true,
            opacity: 0.28,
            side: THREE.DoubleSide,
            depthWrite: false,
          }),
        ),
      );
    }

    if (this.showCrown) this.root.add(pointCloud(positions, this.data.crown, 0xe25b4c, clip));
    if (this.showPin) this.root.add(pointCloud(positions, this.data.pin, 0x3ec6d8, clip));
    if (this.showSkirt) this.root.add(pointCloud(positions, this.data.skirt, 0xd7a441, clip));
  }

  private clipPlane(): { axis: number; value: number } {
    const min = this.bounds.min.getComponent(this.clipAxis);
    const max = this.bounds.max.getComponent(this.clipAxis);
    return { axis: this.clipAxis, value: min + (max - min) * this.clipT };
  }

  private resize() {
    const w = this.canvas.clientWidth || this.canvas.parentElement?.clientWidth || 800;
    const h = this.canvas.clientHeight || this.canvas.parentElement?.clientHeight || 600;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / Math.max(h, 1);
    this.camera.updateProjectionMatrix();
  }

  private animate = () => {
    requestAnimationFrame(this.animate);
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  };
}

const HEX_FACES = [
  [0, 3, 2, 1],
  [4, 5, 6, 7],
  [0, 1, 5, 4],
  [1, 2, 6, 5],
  [2, 3, 7, 6],
  [3, 0, 4, 7],
];

function exposedFaces(
  positions: Float32Array,
  cells: Uint32Array,
  cornersPerCell: number,
  clip: { axis: number; value: number } | null,
) {
  const kept: number[] = [];
  const nCell = cells.length / cornersPerCell;
  for (let t = 0; t < nCell; t++) {
    if (clip) {
      let c = 0;
      for (let k = 0; k < cornersPerCell; k++) {
        const id = cells[t * cornersPerCell + k];
        c += positions[id * 3 + clip.axis];
      }
      if (c / cornersPerCell > clip.value) continue;
    }
    kept.push(t);
  }
  const localFaces = cornersPerCell === 8 ? HEX_FACES : TET_FACES;
  const faces = new Map<string, { nodes: number[]; cell: number; count: number }>();
  for (const t of kept) {
    const n: number[] = [];
    for (let k = 0; k < cornersPerCell; k++) n.push(cells[t * cornersPerCell + k]);
    for (const f of localFaces) {
      const nodes = f.map((k) => n[k]);
      const key = nodes.slice().sort((x, y) => x - y).join(",");
      const prev = faces.get(key);
      if (prev) prev.count += 1;
      else faces.set(key, { nodes, cell: t, count: 1 });
    }
  }
  return [...faces.values()].filter((f) => f.count === 1);
}

function qualityColor(q: number): THREE.Color {
  const t = Math.max(0, Math.min(1, q));
  const c = new THREE.Color();
  if (t < 0.5) c.setRGB(0.86, 0.25 + t * 1.1, 0.18);
  else c.setRGB(0.86 - (t - 0.5) * 1.3, 0.78, 0.22 + (t - 0.5) * 0.7);
  return c;
}

function pointCloud(
  positions: Float32Array,
  ids: Uint32Array,
  color: number,
  clip: { axis: number; value: number } | null,
) {
  const kept: number[] = [];
  for (let i = 0; i < ids.length; i++) {
    const id = ids[i];
    if (clip && positions[id * 3 + clip.axis] > clip.value) continue;
    kept.push(positions[id * 3], positions[id * 3 + 1], positions[id * 3 + 2]);
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.Float32BufferAttribute(kept, 3));
  return new THREE.Points(g, new THREE.PointsMaterial({ color, size: 1.7, sizeAttenuation: true }));
}

function pushEdge(out: number[], positions: Float32Array, a: number, b: number) {
  out.push(positions[a * 3], positions[a * 3 + 1], positions[a * 3 + 2]);
  out.push(positions[b * 3], positions[b * 3 + 1], positions[b * 3 + 2]);
}

function boundsOf(positions: Float32Array) {
  const box = new THREE.Box3();
  for (let i = 0; i < positions.length; i += 3) {
    box.expandByPoint(new THREE.Vector3(positions[i], positions[i + 1], positions[i + 2]));
  }
  return box;
}

function dispose(obj: THREE.Object3D) {
  obj.traverse((child) => {
    const mesh = child as THREE.Mesh;
    if (mesh.geometry) mesh.geometry.dispose();
    const mat = mesh.material as THREE.Material | THREE.Material[] | undefined;
    if (Array.isArray(mat)) mat.forEach((m) => m.dispose());
    else mat?.dispose();
  });
}
