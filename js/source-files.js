// ============================================================
// js/source-files.js — absolute paths for point-cloud / splat source files
//
// Scene JSON stores these heavy formats by reference, not by value. A browser
// never learns a picked or dropped file's absolute path, so server.py (which
// runs on the same machine) finds it by name and size, and reads it back when
// the scene is reopened. With a plain static server (python -m http.server)
// or a remote one, the endpoints are missing or refuse: every call here then
// returns null / [] and the viewer falls back to the browse dialog.
// ============================================================

const SOURCE_EXTS = ['ply', 'splat', 'ksplat', 'spz'];

export function isSourceFileName(name) {
  return SOURCE_EXTS.includes(String(name).split('.').pop().toLowerCase());
}

async function _locate(name, size, fresh = false) {
  if (typeof fetch !== 'function' || !isSourceFileName(name)) return [];
  const q = new URLSearchParams({ name });
  if (size != null) q.set('size', String(size));
  if (fresh) q.set('fresh', '1');
  try {
    const r = await fetch('/api/files/locate?' + q);
    if (!r.ok) return [];
    const data = await r.json();
    return Array.isArray(data.paths) ? data.paths : [];
  } catch {
    return [];
  }
}

// The absolute path of a file the user just imported, matched by name and
// exact size (newest first if several match), or null if the server can't
// find it.
export async function locateSourcePath(file) {
  const paths = await _locate(file.name, file.size);
  return paths[0] || null;
}

// Every file under the server's search roots with this name, newest first.
// No size filter: the point is to find a file that moved or was re-exported.
export function searchSourceFiles(name) {
  return _locate(name, null, true);
}

// Read a file by absolute path through the server, reporting progress to a
// load-status card. Resolves to an ArrayBuffer, or null if it isn't there.
export async function fetchSourceFile(path, status) {
  if (typeof fetch !== 'function' || !path) return null;
  let r;
  try {
    r = await fetch('/api/files/read?' + new URLSearchParams({ path }));
  } catch {
    return null;
  }
  if (!r.ok) return null;
  const total = Number(r.headers.get('Content-Length')) || 0;
  if (!r.body || !total) {
    status?.update('Reading file…');
    return await r.arrayBuffer();
  }
  const out = new Uint8Array(total);
  const reader = r.body.getReader();
  let got = 0;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    out.set(value, got);
    got += value.length;
    status?.update('Reading file…', got / total);
  }
  return out.buffer;
}
