/* tslint:disable */
/* eslint-disable */

export class MesherEngine {
    free(): void;
    [Symbol.dispose](): void;
    cad_indices(): Uint32Array;
    cad_positions(): Float32Array;
    cell_corners(): Uint32Array;
    corners_per_cell(): number;
    crown_ids(): Uint32Array;
    export_inp(): string;
    export_json(): string;
    export_msh(): string;
    export_vtk(): string;
    generate(h: number, order: string, smoothing: number, snap: boolean): string;
    load_bytes(data: Uint8Array | number[], filename: string): void;
    load_preset(name: string): void;
    constructor();
    positions(): Float32Array;
    quality_values(): Float32Array;
    skirt_ids(): Uint32Array;
    source_name(): string;
    stats_json(): string;
    surface_indices(): Uint32Array;
    tet_corners(): Uint32Array;
    update_node_sets(crown: number, pin: number, skirt: number): string;
    wrist_ids(): Uint32Array;
}

export type InitInput = RequestInfo | URL | Response | BufferSource | WebAssembly.Module;

export interface InitOutput {
    readonly memory: WebAssembly.Memory;
    readonly __wbg_mesherengine_free: (a: number, b: number) => void;
    readonly mesherengine_cad_indices: (a: number) => [number, number];
    readonly mesherengine_cad_positions: (a: number) => [number, number];
    readonly mesherengine_cell_corners: (a: number) => [number, number];
    readonly mesherengine_corners_per_cell: (a: number) => number;
    readonly mesherengine_crown_ids: (a: number) => [number, number];
    readonly mesherengine_export_inp: (a: number) => [number, number, number, number];
    readonly mesherengine_export_json: (a: number) => [number, number, number, number];
    readonly mesherengine_export_msh: (a: number) => [number, number, number, number];
    readonly mesherengine_export_vtk: (a: number) => [number, number, number, number];
    readonly mesherengine_generate: (a: number, b: number, c: number, d: number, e: number, f: number) => [number, number, number, number];
    readonly mesherengine_load_bytes: (a: number, b: number, c: number, d: number, e: number) => [number, number];
    readonly mesherengine_load_preset: (a: number, b: number, c: number) => [number, number];
    readonly mesherengine_new: () => number;
    readonly mesherengine_positions: (a: number) => [number, number];
    readonly mesherengine_quality_values: (a: number) => [number, number];
    readonly mesherengine_skirt_ids: (a: number) => [number, number];
    readonly mesherengine_source_name: (a: number) => [number, number];
    readonly mesherengine_stats_json: (a: number) => [number, number];
    readonly mesherengine_surface_indices: (a: number) => [number, number];
    readonly mesherengine_tet_corners: (a: number) => [number, number];
    readonly mesherengine_update_node_sets: (a: number, b: number, c: number, d: number) => [number, number, number, number];
    readonly mesherengine_wrist_ids: (a: number) => [number, number];
    readonly __wbindgen_free: (a: number, b: number, c: number) => void;
    readonly __wbindgen_malloc: (a: number, b: number) => number;
    readonly __wbindgen_realloc: (a: number, b: number, c: number, d: number) => number;
    readonly __wbindgen_externrefs: WebAssembly.Table;
    readonly __externref_table_dealloc: (a: number) => void;
    readonly __wbindgen_start: () => void;
}

export type SyncInitInput = BufferSource | WebAssembly.Module;

/**
 * Instantiates the given `module`, which can either be bytes or
 * a precompiled `WebAssembly.Module`.
 *
 * @param {{ module: SyncInitInput }} module - Passing `SyncInitInput` directly is deprecated.
 *
 * @returns {InitOutput}
 */
export function initSync(module: { module: SyncInitInput } | SyncInitInput): InitOutput;

/**
 * If `module_or_path` is {RequestInfo} or {URL}, makes a request and
 * for everything else, calls `WebAssembly.instantiate` directly.
 *
 * @param {{ module_or_path: InitInput | Promise<InitInput> }} module_or_path - Passing `InitInput` directly is deprecated.
 *
 * @returns {Promise<InitOutput>}
 */
export default function __wbg_init (module_or_path?: { module_or_path: InitInput | Promise<InitInput> } | InitInput | Promise<InitInput>): Promise<InitOutput>;
