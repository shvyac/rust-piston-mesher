import { existsSync } from "node:fs";
import { spawnSync } from "node:child_process";

const wasmJs = "src/wasm/piston_mesher_core.js";
const wasmBin = "src/wasm/piston_mesher_core_bg.wasm";

function run(cmd, args) {
  const r = spawnSync(cmd, args, { stdio: "inherit", shell: false });
  if (r.status !== 0) {
    process.exit(r.status ?? 1);
  }
}

const hasWasmPack = spawnSync("wasm-pack", ["--version"], { stdio: "ignore" }).status === 0;
if (hasWasmPack) {
  run("wasm-pack", [
    "build",
    "crates/piston-mesher-core",
    "--target",
    "web",
    "--release",
    "--out-dir",
    "../../src/wasm",
    "--out-name",
    "piston_mesher_core",
  ]);
} else if (!existsSync(wasmJs) || !existsSync(wasmBin)) {
  console.error("WASM artifacts are missing and wasm-pack is not available.");
  process.exit(1);
}

run("npx", ["vite", "build"]);
