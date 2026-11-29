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

// Ask server.py for files with this name. Resolves to
// { matches, others }, each [{ path, size, distance }]: `matches` are
// same-size files when a size is given (all name matches otherwise), `others`
// the name-only matches. With `near` (the file's old absolute path) the
// server searches outward from that folder and `distance` is how many folder
// levels up it had to go; without it, distance is null. `fresh` makes the
// server re-walk the disk instead of using its recent index.
export async function findSourceFile(name, { size = null, near = null, fresh = false } = {}) {
  const none = { matches: [], others: [] };
  if (typeof fetch !== 'function' || !isSourceFileName(name)) return none;
  const q = new URLSearchParams({ name });
  if (size != null) q.set('size', String(size));
  if (near) q.set('near', near);
  if (fresh) q.set('fresh', '1');
  try {
    const r = await fetch('/api/files/locate?' + q);
    if (!r.ok) return none;
    const data = await r.json();
    return {
      matches: Array.isArray(data.matches) ? data.matches : [],
      others: Array.isArray(data.others) ? data.others : [],
    };
  } catch {
    return none;
  }
}

// The absolute path of a file the user just imported, matched by name and
// exact size (newest first if several match), or null if the server can't
// find it.
export async function locateSourcePath(file) {
  const { matches } = await findSourceFile(file.name, { size: file.size });
  return matches[0]?.path || null;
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
