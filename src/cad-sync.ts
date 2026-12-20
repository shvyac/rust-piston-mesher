/** Shared CAD → Mesher handoff protocol (must match rust-piston-cad). */

export const SYNC_DB_NAME = "cae-suite-sync-v1";
export const SYNC_DB_VERSION = 1;
export const SYNC_STORE = "handoff";
export const SYNC_RECORD_KEY = "cad-to-mesher";
export const SYNC_CHANNEL_NAME = "cae-suite-sync-v1";
export const AUTO_SYNC_STORAGE_KEY = "piston-mesher-auto-sync-cad";

export type CadToMesherRecord = {
  version: 1;
  timestamp: number;
  filename: string;
  stlBytes: ArrayBuffer;
  source: "piston-cad";
};

export type CadUpdatedMessage = {
  type: "cad-updated";
  timestamp: number;
  filename: string;
};

export type MesherRequestCadMessage = {
  type: "mesher-request-cad";
};

export type SyncChannelMessage = CadUpdatedMessage | MesherRequestCadMessage | { type: string };

let dbPromise: Promise<IDBDatabase | null> | null = null;
let channel: BroadcastChannel | null = null;
let channelTried = false;

function indexedDbAvailable(): boolean {
  try {
    return typeof indexedDB !== "undefined" && indexedDB != null;
  } catch {
    return false;
  }
}

function broadcastChannelAvailable(): boolean {
  try {
    return typeof BroadcastChannel === "function";
  } catch {
    return false;
  }
}

export function readAutoSyncPreference(): boolean {
  try {
    const raw = localStorage.getItem(AUTO_SYNC_STORAGE_KEY);
    if (raw == null) return true;
    return raw !== "0" && raw !== "false";
  } catch {
    return true;
  }
}

export function writeAutoSyncPreference(enabled: boolean): void {
  try {
    localStorage.setItem(AUTO_SYNC_STORAGE_KEY, enabled ? "1" : "0");
  } catch {
    // Private mode or blocked storage should not break the mesher.
  }
}

function openSyncDb(): Promise<IDBDatabase | null> {
  if (!indexedDbAvailable()) return Promise.resolve(null);
  if (dbPromise) return dbPromise;
  dbPromise = new Promise((resolve) => {
    try {
      const req = indexedDB.open(SYNC_DB_NAME, SYNC_DB_VERSION);
      req.onupgradeneeded = () => {
        try {
          const db = req.result;
          if (!db.objectStoreNames.contains(SYNC_STORE)) {
            db.createObjectStore(SYNC_STORE);
          }
        } catch {
          // Leave the database as-is; later reads will fail closed.
        }
      };
      req.onsuccess = () => resolve(req.result);
      req.onerror = () => {
        dbPromise = null;
        resolve(null);
      };
      req.onblocked = () => {
        dbPromise = null;
        resolve(null);
      };
    } catch {
      dbPromise = null;
      resolve(null);
    }
  });
  return dbPromise;
}

function asArrayBuffer(value: unknown): ArrayBuffer | null {
  if (value instanceof ArrayBuffer) return value;
  if (ArrayBuffer.isView(value)) {
    const view = value as ArrayBufferView;
    const copy = new Uint8Array(view.byteLength);
    copy.set(new Uint8Array(view.buffer, view.byteOffset, view.byteLength));
    return copy.buffer;
  }
  return null;
}

export function parseCadToMesherRecord(value: unknown): CadToMesherRecord | null {
  if (!value || typeof value !== "object") return null;
  const rec = value as Record<string, unknown>;
  if (rec.version !== 1) return null;
  if (typeof rec.timestamp !== "number" || !Number.isFinite(rec.timestamp)) return null;
  if (typeof rec.filename !== "string" || rec.filename.length === 0) return null;
  if (rec.source !== "piston-cad") return null;
  const stlBytes = asArrayBuffer(rec.stlBytes);
  if (!stlBytes || stlBytes.byteLength === 0) return null;
  return {
    version: 1,
    timestamp: rec.timestamp,
    filename: rec.filename,
    stlBytes,
    source: "piston-cad",
  };
}

export async function readCadToMesherRecord(): Promise<CadToMesherRecord | null> {
  const db = await openSyncDb();
  if (!db) return null;
  if (!db.objectStoreNames.contains(SYNC_STORE)) return null;
  return new Promise((resolve) => {
    try {
      const tx = db.transaction(SYNC_STORE, "readonly");
      const req = tx.objectStore(SYNC_STORE).get(SYNC_RECORD_KEY);
      req.onsuccess = () => resolve(parseCadToMesherRecord(req.result));
      req.onerror = () => resolve(null);
      tx.onabort = () => resolve(null);
    } catch {
      resolve(null);
    }
  });
}

export async function readCadToMesherRecordWithRetry(
  attempts = 8,
  delayMs = 40,
): Promise<CadToMesherRecord | null> {
  for (let i = 0; i < attempts; i++) {
    const rec = await readCadToMesherRecord();
    if (rec) return rec;
    if (i < attempts - 1) {
      await new Promise((r) => setTimeout(r, delayMs));
    }
  }
  return null;
}

export function getSyncChannel(): BroadcastChannel | null {
  if (channelTried) return channel;
  channelTried = true;
  if (!broadcastChannelAvailable()) {
    channel = null;
    return null;
  }
  try {
    channel = new BroadcastChannel(SYNC_CHANNEL_NAME);
  } catch {
    channel = null;
  }
  return channel;
}

export function postMesherRequestCad(): void {
  const ch = getSyncChannel();
  if (!ch) return;
  try {
    const msg: MesherRequestCadMessage = { type: "mesher-request-cad" };
    ch.postMessage(msg);
  } catch {
    // Channel may be closed or unavailable.
  }
}

export function isCadUpdatedMessage(data: unknown): data is CadUpdatedMessage {
  if (!data || typeof data !== "object") return false;
  const msg = data as Record<string, unknown>;
  return msg.type === "cad-updated";
}

export function formatSyncTime(timestamp: number): string {
  const d = new Date(timestamp);
  if (Number.isNaN(d.getTime())) return "--:--:--";
  const hh = String(d.getHours()).padStart(2, "0");
  const mm = String(d.getMinutes()).padStart(2, "0");
  const ss = String(d.getSeconds()).padStart(2, "0");
  return `${hh}:${mm}:${ss}`;
}

export function stlBytesToUint8Array(stlBytes: ArrayBuffer): Uint8Array {
  return new Uint8Array(stlBytes.slice(0));
}
