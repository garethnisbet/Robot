// ============================================================
// js/stl.js — STL/OBJ/PLY/GLB import, file-based scene save/load,
//             primitive creation, STL list UI,
//             selection, transform mode, parent assignment
// ============================================================
import * as THREE from 'three';
import { STLLoader }  from 'three/addons/loaders/STLLoader.js';
import { OBJLoader }  from 'three/addons/loaders/OBJLoader.js';
import { MTLLoader }  from 'three/addons/loaders/MTLLoader.js';
import { PLYLoader }  from 'three/addons/loaders/PLYLoader.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { CSS2DObject } from 'three/addons/renderers/CSS2DRenderer.js';
import { MeshBVH } from 'three-mesh-bvh';
import { DropInViewer, SceneFormat } from 'gaussian-splats-3d';

import * as State from './state.js';
import { removeCollisionMesh } from './collision.js';
import { refreshObjectLockSelect } from './locks.js';
import { dbSaveFileHandle, dbLoadFileHandle } from './storage.js';
import { beginLoad, nextPaint, readFileWithProgress } from './load-status.js';
import { locateSourcePath, findSourceFile, fetchSourceFile } from './source-files.js';

// ============================================================
// Loaders & colour palette
// ============================================================
const stlLoader         = new STLLoader();
const objLoader         = new OBJLoader();
const plyLoader         = new PLYLoader();
const gltfImportLoader  = new GLTFLoader();

export const stlColors = [0x44aaff, 0xff6644, 0x44ff88, 0xffaa22, 0xcc44ff, 0xff4488, 0x22ddcc, 0xaadd22];

// Helper: consume the next color slot and return the color
function nextColor() {
  const idx = State.stlColorIdx;
  State.setStlColorIdx(idx + 1);
  return stlColors[idx % stlColors.length];
}

// ============================================================
// Scene state save/load (file-based)
// ============================================================

function _arrayBufferToBase64(buf) {
  const bytes = new Uint8Array(buf);
  let binary = '';
  for (let i = 0; i < bytes.length; i++) binary += String.fromCharCode(bytes[i]);
  return btoa(binary);
}

function _base64ToArrayBuffer(b64) {
  const binary = atob(b64);
  const bytes = new Uint8Array(binary.length);
  for (let i = 0; i < binary.length; i++) bytes[i] = binary.charCodeAt(i);
  return bytes.buffer;
}

// Convert runtime parentLink (devId:linkName) to stable index-based format (devIndex:linkName)
function _parentLinkToStable(parentLink) {
  if (!parentLink || !parentLink.includes(':')) return parentLink;
  const [devId, linkName] = parentLink.split(':', 2);
  const devIdx = State.devices.findIndex(d => d.id === devId);
  if (devIdx < 0) return null;
  return devIdx + ':' + linkName;
}

function _buildDevicesPayload() {
  return State.devices.map((dev) => {
    const entry = {
      configFile: dev.configFile,
      name: dev.name,
      jointAngles: [...dev.jointAngles],
      position: [dev.rootGroup.position.x, dev.rootGroup.position.y, dev.rootGroup.position.z],
      rotation: [dev.rootGroup.rotation.x, dev.rootGroup.rotation.y, dev.rootGroup.rotation.z],
      visible: dev.rootGroup.visible,
      opacity: dev.opacity ?? 1,
      parentLink: _parentLinkToStable(dev.parentLink),
    };
    if (dev.type === 'hexapod') entry.platformPose = [...dev.platformPose];
    // The object the arm's IK target is locked to, by id.
    if (dev.ikLock) entry.ikLock = dev.ikLock.entry.stlId;
    return entry;
  });
}

function _buildCameraPayload() {
  const cam = State.camera;
  const ctrl = State.orbitControls;
  return {
    position: [cam.position.x, cam.position.y, cam.position.z],
    target: [ctrl.target.x, ctrl.target.y, ctrl.target.z],
  };
}

function _buildSTLPayload(entry, bufferFn, includeHeavyBuffers) {
  const m = entry.mesh;
  const rec = {
    id: entry.stlId,
    name: entry.name,
    color: entry.color,
    opacity: entry.opacity,
    fileType: entry.fileType || 'stl',
    isPointCloud: entry.isPointCloud || false,
    isSplat: entry.isSplat || false,
    position: [m.position.x, m.position.y, m.position.z],
    rotation: [m.rotation.x, m.rotation.y, m.rotation.z],
    scale: [m.scale.x, m.scale.y, m.scale.z],
    visible: m.visible,
    parentLink: _parentLinkToStable(entry.parentLink),
  };
  // bufferFn === null builds a metadata-only record (buffers saved separately).
  // Splat and point-cloud buffers are huge, so file exports store only the
  // source file name and reload the data from disk — unless the source file is
  // unknown, in which case the buffer is embedded so the object isn't lost.
  const heavy = entry.isSplat || entry.isPointCloud;
  const skipBuffer = heavy && !includeHeavyBuffers && entry._fileName;
  if (bufferFn && !skipBuffer) rec.buffer = bufferFn(entry._buffer);
  if (heavy && entry._fileName) rec.sourceFile = entry._fileName;
  // Absolute path (found by server.py at import) so a scene load can read the
  // file straight back; the size lets a search tell same-named files apart.
  if (heavy && entry._sourcePath) rec.sourcePath = entry._sourcePath;
  if (heavy && entry._buffer) rec.sourceSize = entry._buffer.byteLength;
  if (entry.isSplat) rec.splatTint = entry._splatTint ?? 0xffffff;
  if (entry.isPointCloud) {
    rec.pointSize = entry.pointSize ?? DEFAULT_POINT_SIZE;
    rec.pointShape = entry.pointShape || 'square';
  }
  if (entry.origin && entry.origin.lengthSq() > 0) rec.origin = entry.origin.toArray();
  if (entry.lockedTo) rec.lockedTo = entry.lockedTo.stlId;
  return rec;
}

export function buildScenePayload() {
  const stls = State.importedSTLs.map(entry => _buildSTLPayload(entry, _arrayBufferToBase64, false));
  return { version: 1, devices: _buildDevicesPayload(), stls, camera: _buildCameraPayload(), floorSize: State.floorSize };
}

// DB variant — stores raw ArrayBuffers (no base64), used by IndexedDB auto-save.
export function buildScenePayloadForDB() {
  const stls = State.importedSTLs.map(entry => _buildSTLPayload(entry, buf => buf, true));
  return { version: 1, devices: _buildDevicesPayload(), stls, camera: _buildCameraPayload(), floorSize: State.floorSize };
}

// Metadata-only DB payload — omits the heavy mesh/point-cloud/splat buffers,
// which are saved separately (keyed by stl id) and merged back on restore.
// Cheap enough to clone into IndexedDB on every auto-save tick.
export function buildSceneMetadataForDB() {
  const stls = State.importedSTLs.map(entry => _buildSTLPayload(entry, null, false));
  return { version: 1, devices: _buildDevicesPayload(), stls, camera: _buildCameraPayload(), floorSize: State.floorSize };
}

// The heavy buffers only, keyed by stl id. Re-written only when the buffer set
// actually changes (see sceneBufferSignature).
export function buildSceneBuffersForDB() {
  const buffers = State.importedSTLs
    .filter(e => e._buffer)
    .map(e => ({ id: e.stlId, buffer: e._buffer }));
  return { version: 1, buffers };
}

// Cheap fingerprint of the heavy buffer set (ids + byte lengths). While this is
// unchanged between auto-saves, the buffers record is left untouched and only
// the lightweight metadata is re-written — avoiding the multi-MB structured
// clone that otherwise hitched the frame every 30 s.
export function sceneBufferSignature() {
  return State.importedSTLs
    .map(e => e.stlId + ':' + (e._buffer ? e._buffer.byteLength : 0))
    .join(',');
}

export async function exportSceneState() {
  const payload = buildScenePayload();
  console.log('[Save Scene]', payload.devices.length, 'devices,', payload.stls.length, 'objects');
  for (const d of payload.devices) console.log('  device:', d.name, 'joints:', d.jointAngles.map(a => (a * 180 / Math.PI).toFixed(1)));
  for (const s of payload.stls) console.log('  object:', s.name, 'pos:', s.position, 'rot:', s.rotation, 'parent:', s.parentLink);

  const json = JSON.stringify(payload, null, 2);
  const blob = new Blob([json], { type: 'application/json' });

  if (window.showSaveFilePicker) {
    try {
      const handle = await window.showSaveFilePicker({
        suggestedName: 'scene_state.json',
        types: [{
          description: 'Scene JSON',
          accept: { 'application/json': ['.json'] },
        }],
      });
      const writable = await handle.createWritable();
      await writable.write(blob);
      await writable.close();
      return;
    } catch (e) {
      if (e.name === 'AbortError') return; // user cancelled
    }
  }
  // Fallback for browsers without File System Access API
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = 'scene_state.json';
  a.click();
  URL.revokeObjectURL(url);
}

export async function importSceneState(file) {
  const text = await file.text();
  const data = JSON.parse(text);
  if (!data.version || !data.stls) throw new Error('Invalid scene file');
  return data;
}

// Convert stable index-based parentLink (devIndex:linkName) back to runtime (devId:linkName)
// Also handles legacy format (devId:linkName) from older save files
function _parentLinkFromStable(parentLink) {
  if (!parentLink || !parentLink.includes(':')) return parentLink;
  const [idxStr, linkName] = parentLink.split(':', 2);
  // Try index-based format first (e.g. "0:L1")
  const devIdx = parseInt(idxStr, 10);
  if (!isNaN(devIdx) && devIdx >= 0 && devIdx < State.devices.length) {
    return State.devices[devIdx].id + ':' + linkName;
  }
  // Legacy format (e.g. "dev_0:L1") — search by link name across all devices
  for (const dev of State.devices) {
    if (dev.linkToJoint[linkName] !== undefined ||
        (dev.parentGroups && dev.parentGroups[linkName])) {
      return dev.id + ':' + linkName;
    }
  }
  return null;
}

// Remember where a splat/point-cloud file came from so a later scene load can
// offer to reload it from the same location. Called from the import paths in
// main.js. (Scene JSON stores only transforms for these heavy formats.)
export function rememberSourceFileHandle(name, handle) {
  const ext = name.split('.').pop().toLowerCase();
  if (!['ply', 'splat', 'ksplat', 'spz'].includes(ext)) return;
  dbSaveFileHandle(name, handle).catch(() => {});
}

// Modal offering to restore the scene's splat/point-cloud file(s). `wanted`
// is [{ name, path, size }], path being where the scene last saw the file.
// Resolves to a Map of file name -> File or { path } (possibly empty), or
// null if the user skips.
//
// Browse and "Load last location" need transient user activation:
// showOpenFilePicker() and FileSystemFileHandle.requestPermission() throw
// without it. A scene load is many seconds of device GLB fetches past the
// click that started it, so the activation from that click is long gone — the
// picker must be opened from a button in *this* dialog, synchronously inside
// the click handler, and never from the restore flow itself. Search needs no
// activation: server.py looks for the files by name and reads them by path.
function _promptForSourceFiles(wanted, handles) {
  const names = wanted.map(w => w.name);
  return new Promise((resolve) => {
    const overlay = document.createElement('div');
    overlay.style.cssText =
      'position:fixed;inset:0;background:rgba(0,0,0,0.6);z-index:10000;' +
      'display:flex;align-items:center;justify-content:center;';
    const box = document.createElement('div');
    box.style.cssText =
      'background:#1e1e28;color:#eee;padding:20px 24px;border-radius:8px;' +
      'max-width:560px;max-height:80vh;overflow:auto;font:13px/1.5 sans-serif;' +
      'box-shadow:0 4px 24px rgba(0,0,0,0.5);';

    const title = document.createElement('div');
    title.style.cssText = 'font-weight:bold;margin-bottom:8px;';
    title.textContent = 'Scene references external file' + (names.length > 1 ? 's' : '');
    box.appendChild(title);

    const anyPath = wanted.some(w => w.path);
    const anyCandidates = wanted.some(w => w.candidates?.length);
    const msg = document.createElement('div');
    msg.style.cssText = 'margin-bottom:8px;color:#bbb;';
    msg.textContent = (anyPath
      ? 'The point cloud / splat data was not found where the scene expected it' +
        (anyCandidates ? ', and the search found no single exact match nearby. Pick a file below, or browse. '
                       : ', and a search found nothing with the same name. ')
      : 'Only the position and orientation were saved in the scene file. ') +
      'Load the data to place ' + (names.length > 1 ? 'them' : 'it') + ' correctly.';
    box.appendChild(msg);

    // One row per file; Search fills each row's candidate list.
    const rows = new Map();
    for (const w of wanted) {
      const row = document.createElement('div');
      row.style.cssText = 'margin:6px 0;';
      const nameEl = document.createElement('div');
      nameEl.style.cssText = 'color:#8cf;word-break:break-all;';
      nameEl.textContent = w.name + (handles.has(w.name) || w.path ? '' : '  (location not remembered)');
      row.appendChild(nameEl);
      if (w.path) {
        const pathEl = document.createElement('div');
        pathEl.style.cssText = 'color:#888;font-size:11px;word-break:break-all;';
        pathEl.textContent = 'Expected at: ' + w.path;
        row.appendChild(pathEl);
      }
      const results = document.createElement('div');
      results.style.cssText = 'font-size:11px;margin-top:2px;';
      row.appendChild(results);
      box.appendChild(row);
      rows.set(w.name, results);
    }

    const btnRow = document.createElement('div');
    btnRow.style.cssText = 'display:flex;gap:8px;margin-top:14px;justify-content:flex-end;flex-wrap:wrap;';
    const mkBtn = (label, primary, onClick) => {
      const b = document.createElement('button');
      b.textContent = label;
      b.style.cssText =
        'width:auto;margin:0;padding:6px 14px;border-radius:5px;border:1px solid #555;cursor:pointer;' +
        (primary ? 'background:#3a6ea5;color:#fff;border-color:#3a6ea5;' : 'background:#333;color:#ddd;');
      b.addEventListener('click', onClick);
      return b;
    };

    // Only offered when at least one file has a remembered location.
    const haveHandles = names.some(n => handles.has(n));
    if (haveHandles) {
      btnRow.appendChild(mkBtn('Load last location', true, async () => {
        overlay.remove();
        const map = new Map();
        for (const n of names) {
          const handle = handles.get(n);
          if (!handle) continue;
          try {
            let perm = await handle.queryPermission({ mode: 'read' });
            if (perm !== 'granted') perm = await handle.requestPermission({ mode: 'read' });
            if (perm !== 'granted') throw new Error('read permission denied');
            _mapFile(map, await handle.getFile());
          } catch (err) {
            // Moved, renamed or refused: forget the handle so the next round
            // offers Browse rather than a button that just failed.
            handles.delete(n);
            console.warn('[Load Scene] Could not reload from last location:', n, err);
          }
        }
        resolve(map);
      }));
    }

    // A file's candidate list: radio buttons, nearest first, the first one
    // preselected. Files whose size differs from the saved one are flagged.
    const showCandidates = (w, list) => {
      const results = rows.get(w.name);
      results.textContent = '';
      if (list.length === 0) {
        results.style.color = '#f99';
        results.textContent = 'No file with this name under the server\u2019s search roots.';
        return false;
      }
      results.style.color = '#ccc';
      list.forEach((m, i) => {
        const lab = document.createElement('label');
        lab.style.cssText = 'display:flex;gap:6px;align-items:flex-start;cursor:pointer;word-break:break-all;margin:2px 0;';
        const radio = document.createElement('input');
        radio.type = 'radio';
        radio.name = 'src_' + w.name;
        radio.value = m.path;
        radio.checked = i === 0;
        radio.style.cssText = 'margin-top:2px;flex:none;';
        const txt = document.createElement('span');
        txt.textContent = m.path;
        if (w.size && m.size != null && m.size !== w.size) {
          const note = document.createElement('span');
          note.style.color = '#d9a050';
          note.textContent = '  (different size from the saved file)';
          txt.appendChild(note);
        }
        lab.append(radio, txt);
        results.appendChild(lab);
      });
      return true;
    };

    // Search again on demand: a fresh walk outward from the old folder,
    // listing every file with the name, nearest first.
    const searchBtn = mkBtn(anyCandidates ? 'Search again' : 'Search\u2026', !haveHandles && !anyCandidates, async () => {
      searchBtn.disabled = true;
      searchBtn.textContent = 'Searching\u2026';
      let found = 0;
      for (const w of wanted) {
        rows.get(w.name).textContent = 'Searching\u2026';
        const { matches } = await findSourceFile(w.name, { near: w.path, fresh: true });
        if (showCandidates(w, matches.filter(m => m.path !== w.path))) found++;
      }
      searchBtn.textContent = found ? 'Search again' : 'Search\u2026';
      searchBtn.disabled = false;
      useBtn.style.display = found ? '' : 'none';
    });
    btnRow.appendChild(searchBtn);

    const useBtn = mkBtn('Use selected', true, () => {
      const map = new Map();
      for (const w of wanted) {
        const sel = rows.get(w.name).querySelector('input[type=radio]:checked');
        if (sel) map.set(w.name, { path: sel.value });
      }
      overlay.remove();
      resolve(map);
    });
    useBtn.style.display = anyCandidates ? '' : 'none';
    for (const w of wanted) if (w.candidates?.length) showCandidates(w, w.candidates);
    btnRow.appendChild(useBtn);

    // Called synchronously from the click so the picker still has activation.
    btnRow.appendChild(mkBtn('Browse…', false, () => {
      overlay.remove();
      resolve(_pickSourceFiles(names));
    }));
    btnRow.appendChild(mkBtn('Skip', false, () => {
      overlay.remove();
      resolve(null);
    }));

    box.appendChild(btnRow);
    overlay.appendChild(box);
    document.body.appendChild(overlay);
  });
}

function _mapFile(map, file) {
  map.set(file.name, file);
  map.set(file.name.toLowerCase(), file);
}

// Must be called synchronously from a click handler — see _promptForSourceFiles.
async function _pickSourceFiles(expectedNames) {
  const extensions = [...new Set(expectedNames.map(n => '.' + n.split('.').pop().toLowerCase()))];
  const map = new Map();

  if (window.showOpenFilePicker) {
    let handles = null;
    try {
      handles = await window.showOpenFilePicker({
        multiple: true,
        types: [{
          description: 'Point cloud / splat files',
          accept: { 'application/octet-stream': extensions },
        }],
      });
    } catch (err) {
      if (err && err.name === 'AbortError') return map;      // user cancelled
      // Anything else (most often a lost user gesture) is a real failure, not
      // a cancel: fall through to the plain file input rather than silently
      // dropping every object in the scene that needed a file.
      console.warn('[Load Scene] File picker unavailable, falling back to file input:', err);
    }
    if (handles) {
      for (const handle of handles) {
        try {
          _mapFile(map, await handle.getFile());
          dbSaveFileHandle(handle.name, handle).catch(() => {});
        } catch (err) {
          console.warn('[Load Scene] Could not read picked file:', handle.name, err);
        }
      }
      return map;
    }
  }

  await new Promise((resolve) => {
    const input = document.createElement('input');
    input.type = 'file';
    input.multiple = true;
    input.accept = extensions.join(',');
    input.style.display = 'none';
    document.body.appendChild(input);
    let done = false;
    const cleanup = () => {
      if (done) return;
      done = true;
      if (input.parentNode) input.parentNode.removeChild(input);
      resolve();
    };
    input.addEventListener('change', () => {
      for (const file of input.files) _mapFile(map, file);
      cleanup();
    });
    input.addEventListener('cancel', cleanup);
    window.addEventListener('focus', function onFocus() {
      setTimeout(() => {
        if (!done && input.files.length === 0) cleanup();
        window.removeEventListener('focus', onFocus);
      }, 500);
    });
    input.click();
  });

  return map;
}

// Geometry of a saved mesh object, parsed the way a scene restore does it.
// Point clouds and splats are not meshes and are handled separately.
export async function parseMeshGeometry(buffer, fileType) {
  if (fileType === 'stl') {
    const geometry = stlLoader.parse(buffer);
    geometry.computeVertexNormals();
    return geometry;
  }
  if (fileType === 'ply') {
    const geometry = plyLoader.parse(buffer);
    geometry.computeVertexNormals();
    return geometry;
  }
  if (fileType === 'obj') {
    return _mergeObject3D(objLoader.parse(new TextDecoder().decode(buffer)));
  }
  if (fileType === 'glb') {
    const gltf = await new Promise((resolve, reject) =>
      gltfImportLoader.parse(buffer, '', resolve, reject));
    return _mergeObject3D(gltf.scene);
  }
  throw new Error(`not a mesh file type: ${fileType}`);
}

export async function restoreSTLsFromState(records) {
  console.log('[Load Scene v3] Restoring', records.length, 'objects — two-phase restore');

  // ── Pre-phase: resolve missing splat/point-cloud files (scene JSON stores
  // only the transform and source file name, not the heavy buffer). The user
  // is asked once per round: reload from the remembered location, browse, or
  // skip. Browsing has to be driven from that dialog's own button — by the
  // time we get here the scene load has burned through any user activation.
  // Older saves used `splatFile`; newer ones use `sourceFile` for both types.
  const _srcNameOf = r => r.sourceFile || r.splatFile;
  const missingFiles = records.filter(r => (r.isSplat || r.isPointCloud) && !r.buffer && _srcNameOf(r));
  if (missingFiles.length > 0) {
    console.log('[Load Scene] Need source files:', missingFiles.map(_srcNameOf).join(', '));
    const loadingEl = document.getElementById('loading');

    // Each file is looked for automatically, one progress card per file:
    //   1. the absolute path saved with the scene;
    //   2. the folder that another file from the same old folder turned up in
    //      (scans usually move together);
    //   3. a server-side search outward from the old folder, nearest first.
    //      A single nearest file with the saved name and size loads without
    //      asking. Anything less certain is offered in the dialog instead.
    // Duplicated objects share a file, so each path is read only once.
    const byPath = new Map();
    const readPath = async (path, st) => {
      if (!byPath.has(path)) byPath.set(path, await fetchSourceFile(path, st));
      return byPath.get(path);
    };
    const dirOf = p => p.replace(/[\\/][^\\/]*$/, '');
    const movedDirs = new Map();                 // old folder -> new folder
    const candidates = new Map();                // file name -> matches for the dialog
    let indexFresh = false;
    const resolveAt = (rec, path, buf, st) => {
      if (rec.sourcePath && path !== rec.sourcePath) movedDirs.set(dirOf(rec.sourcePath), dirOf(path));
      rec.buffer = buf;
      const moved = rec.sourcePath && path !== rec.sourcePath;
      rec.sourcePath = path;
      st.done(moved ? 'Found at ' + path : 'Read from saved path');
      console.log('[Load Scene] Source file:', _srcNameOf(rec), '←', path);
    };

    for (const rec of missingFiles) {
      const name = _srcNameOf(rec);
      const size = rec.sourceSize || null;
      const sameSize = buf => !size || buf.byteLength === size;

      // Another record already resolved the same file.
      const known = rec.sourcePath && byPath.get(rec.sourcePath);
      if (known) { rec.buffer = known; continue; }

      const st = beginLoad(name, size || 0);
      if (rec.sourcePath) {
        st.update('Reading saved path…');
        const buf = await readPath(rec.sourcePath, st);
        if (buf) { resolveAt(rec, rec.sourcePath, buf, st); continue; }
      }

      const oldDir = rec.sourcePath ? dirOf(rec.sourcePath) : null;
      if (oldDir && movedDirs.has(oldDir)) {
        const guess = movedDirs.get(oldDir) + rec.sourcePath.slice(oldDir.length);
        st.update('Trying the folder the other files moved to…');
        const buf = await readPath(guess, st);
        if (buf && sameSize(buf)) { resolveAt(rec, guess, buf, st); continue; }
      }

      st.update(rec.sourcePath ? 'Not at saved path; searching nearby folders…' : 'Searching for file…');
      // Without a saved path the server walks its whole index: refresh it once.
      const found = await findSourceFile(name, { size, near: rec.sourcePath || null, fresh: !rec.sourcePath && !indexFresh });
      if (!rec.sourcePath) indexFresh = true;
      const sized = size ? found.matches : [];
      const certain = sized.length === 1
        || (sized.length > 1 && sized[0].distance != null && sized[0].distance < sized[1].distance);
      if (certain) {
        st.update('Found; reading…');
        const buf = await readPath(sized[0].path, st);
        if (buf) { resolveAt(rec, sized[0].path, buf, st); continue; }
      }
      const list = size ? [...sized, ...found.others] : found.matches;
      candidates.set(name, list.filter(m => m.path !== rec.sourcePath));
      st.fail(candidates.get(name).length
        ? 'Not found automatically; pick a match in the dialog'
        : 'Not found; locate it manually');
    }

    let remaining = missingFiles.filter(r => !r.buffer);
    const handles = new Map();
    for (const rec of remaining) {
      const name = _srcNameOf(rec);
      const handle = await dbLoadFileHandle(name).catch(() => null);
      if (handle) handles.set(name, handle);
    }

    // Keep asking while each round resolves something — a browse that picks
    // only some of the files should not strand the rest.
    while (remaining.length > 0) {
      if (loadingEl) {
        loadingEl.style.display = 'block';
        loadingEl.textContent = 'Waiting for source file' + (remaining.length > 1 ? 's' : '') + '…';
      }
      const wanted = remaining.map(r => ({
        name: _srcNameOf(r), path: r.sourcePath || null, size: r.sourceSize || null,
        candidates: candidates.get(_srcNameOf(r)) || [],
      }));
      const files = await _promptForSourceFiles(wanted, handles);
      if (!files) break;                                   // skipped

      for (const rec of remaining) {
        const name = _srcNameOf(rec);
        let file = files.get(name) || files.get(name.toLowerCase());
        // One file wanted, one file chosen: accept it even if it was renamed.
        if (!file && remaining.length === 1 && files.size > 0) file = [...files.values()][0];
        if (!file) continue;
        if (file.path) {
          // Picked from a server-side search: read by path, and save that path.
          const st = beginLoad(name, rec.sourceSize || 0);
          st.update('Reading ' + file.path);
          const buf = await readPath(file.path, st);
          if (buf) resolveAt(rec, file.path, buf, st);
          else st.fail('Could not read ' + file.path);
          continue;
        }
        const st = beginLoad(file.name, file.size);
        try {
          rec.buffer = await readFileWithProgress(file, st);
          st.done('Read');
        } catch (err) {
          st.fail(`Failed: ${err?.message || err}`);
          continue;
        }
        // A browsed file has no path in the browser; ask the server for it so
        // the next save records where the file now lives.
        rec.sourcePath = await locateSourcePath(file);
        console.log('[Load Scene] Resolved source file:', name, '←', rec.sourcePath || file.name);
      }

      const next = remaining.filter(r => !r.buffer);
      if (next.length === remaining.length) break;         // no progress
      remaining = next;
    }

    const unresolved = missingFiles.filter(r => !r.buffer).map(_srcNameOf);
    if (unresolved.length > 0) {
      console.warn('[Load Scene] Not restored (no file supplied):', unresolved.join(', '));
    }
    if (loadingEl) {
      loadingEl.style.display = 'block';
      loadingEl.textContent = 'Loading scene...';
    }
  }

  // ── Phase 1: create meshes WITHOUT transforms (default positions) ──
  const created = [];
  for (const rec of records) {
    if ((rec.isSplat || rec.isPointCloud) && !rec.buffer) {
      console.log('[Load Scene] Skipping object (no buffer):', rec.name, '— re-import the file to restore');
      created.push({ rec, entry: null });
      continue;
    }
    // Buffer may be a raw ArrayBuffer (IndexedDB) or a base64 string (file export)
    const buffer = rec.buffer instanceof ArrayBuffer ? rec.buffer : _base64ToArrayBuffer(rec.buffer);
    const fileType = rec.fileType || 'stl';
    // Splats and point clouds are the slow restores: give each a card and let
    // it paint before the synchronous parse/extraction starts.
    const heavy = rec.isSplat || rec.isPointCloud
      || (fileType !== 'ply' && !!_splatFormatMap[fileType])
      || (fileType === 'ply' && (_isPLYGaussianSplat(buffer) || _isPLYPointCloud(buffer)));
    let status = null;
    if (heavy) {
      status = beginLoad(rec.name, buffer.byteLength);
      status.update('Restoring…');
      await nextPaint();
    }
    let entry;
    try {
      entry = await _restoreObject(rec, buffer, fileType, status);
      if (entry && rec.sourcePath) entry._sourcePath = rec.sourcePath;
    } catch (err) {
      if (status) status.fail(`Failed: ${err?.message || err}`);
      throw err;
    }
    // Splats finish asynchronously and close their own card.
    if (status && !entry?.isSplat) {
      const n = entry?.isPointCloud ? entry.mesh.geometry.getAttribute('position')?.count : 0;
      status.done(n ? `Loaded ${n.toLocaleString()} points` : 'Loaded');
    }
    created.push({ rec, entry });
  }

  // ── Phase 2: apply transforms and parent links explicitly ──
  console.log('[Load Scene v3] Phase 2: applying transforms & parents');
  for (const { rec, entry } of created) {
    if (!entry) continue;
    applySavedObjectState(entry, rec);
    const m = entry.mesh;
    console.log('[Restore]', rec.name,
      'pos:', [m.position.x.toFixed(4), m.position.y.toFixed(4), m.position.z.toFixed(4)],
      'rot:', [m.rotation.x.toFixed(4), m.rotation.y.toFixed(4), m.rotation.z.toFixed(4)],
      'scale:', [m.scale.x.toFixed(4), m.scale.y.toFixed(4), m.scale.z.toFixed(4)],
      'parent:', entry.parentLink,
      'meshParent:', m.parent?.name || 'Scene');
  }

  // ── Phase 3: object locks, now that every object exists ──
  for (const { rec, entry } of created) {
    if (!entry || !rec.lockedTo) continue;
    entry.lockedTo = created.find(c => c.entry && c.rec.id === rec.lockedTo)?.entry || null;
  }
}

// Phase-1 restore of one saved object: build it at default transforms.
async function _restoreObject(rec, buffer, fileType, status) {
  const srcName = rec.sourceFile || rec.splatFile || null;
  if (fileType === 'stl') {
    return _addMeshToScene(await parseMeshGeometry(buffer, 'stl'), buffer, 'stl', rec.name, rec.color, rec.id, null);
  }
  if (fileType === 'ply' && (rec.isSplat || _isPLYGaussianSplat(buffer))) {
    return _addSplatToScene(buffer, 'ply', rec.name, rec.color, rec.id, null, srcName, false, status);
  }
  if (fileType === 'ply') {
    if (rec.isPointCloud || _isPLYPointCloud(buffer)) {
      return _addPointsToScene(plyLoader.parse(buffer), buffer, rec.name, rec.color, rec.id, null, srcName);
    }
    return _addMeshToScene(await parseMeshGeometry(buffer, 'ply'), buffer, 'ply', rec.name, rec.color, rec.id, null);
  }
  if (fileType === 'obj') {
    return _addMeshToScene(await parseMeshGeometry(buffer, 'obj'), buffer, 'obj', rec.name, rec.color, rec.id, null);
  }
  if (fileType === 'glb') {
    try {
      return _addMeshToScene(await parseMeshGeometry(buffer, 'glb'), buffer, 'glb', rec.name, rec.color, rec.id, null);
    } catch (e) {
      console.warn('Failed to restore GLB mesh:', rec.name, e);
      return null;
    }
  }
  if (rec.isSplat || (_splatFormatMap[fileType] && fileType !== 'ply')) {
    return _addSplatToScene(buffer, fileType, rec.name, rec.color, rec.id, null, srcName, false, status);
  }
  return null;
}

// Apply one saved object record (transforms, visibility, appearance,
// parent link) to an entry created without transforms. The second phase of
// a scene restore; the headless engine loads scenes through it too.
export function applySavedObjectState(entry, rec) {
  const m = entry.mesh;

  // Apply saved transforms
  if (rec.position) m.position.set(rec.position[0], rec.position[1], rec.position[2]);
  if (rec.rotation) m.rotation.set(rec.rotation[0], rec.rotation[1], rec.rotation[2]);
  if (rec.scale)    m.scale.set(rec.scale[0], rec.scale[1], rec.scale[2]);
  if (rec.visible !== undefined) {
    m.visible = rec.visible;
    syncSTLVisibility(entry);
  }
  if (rec.opacity !== undefined && !entry.isSplat) {
    m.material.opacity = rec.opacity;
    entry.opacity = rec.opacity;
  }
  // Splats apply opacity/tint through shader uniforms (no material.opacity),
  // so restore them onto the entry; updateSplatClip() pushes them each frame.
  if (entry.isSplat) {
    if (rec.opacity !== undefined) entry.opacity = rec.opacity;
    if (rec.splatTint !== undefined) entry._splatTint = rec.splatTint;
  }
  // Saved origin: shift the geometry by the difference, so a sync that
  // repeats the same record leaves it alone.
  if (rec.origin || entry.origin) {
    const delta = new THREE.Vector3().fromArray(rec.origin || [0, 0, 0]);
    if (entry.origin) delta.sub(entry.origin);
    if (delta.lengthSq() > 0) shiftObjectGeometry(entry, delta);
  }
  if (entry.isPointCloud) {
    if (rec.pointSize !== undefined) entry.pointSize = rec.pointSize;
    // Older saves stored a boolean roundPoints instead of pointShape.
    entry.pointShape = rec.pointShape ?? (rec.roundPoints ? 'round' : 'square');
    applyPointCloudSettings(entry);
  }

  // Apply parent link
  const resolvedParent = _parentLinkFromStable(rec.parentLink);
  if (resolvedParent) {
    setSTLParent(entry, resolvedParent, true);
  }
}

// ============================================================
// Object origin
// ============================================================
// An object's origin is the point its gizmo moves and rotates about. It
// starts where the file put it; entry.origin records how far it has been
// moved since, in the object's local units, so a saved scene can redo it.
// Splats have no geometry here to move.
export function canSetOrigin(entry) {
  return !entry.isSplat && !!entry.mesh.geometry?.getAttribute('position');
}

// Move the geometry by -delta in the local frame (its origin by +delta),
// leaving the object's transform alone. Collision data built from the old
// vertices is dropped and rebuilt.
export function shiftObjectGeometry(entry, delta) {
  if (!canSetOrigin(entry)) return;
  const m = entry.mesh;
  m.geometry.translate(-delta.x, -delta.y, -delta.z);
  if (m.geometry.boundsTree) m.geometry.boundsTree = new MeshBVH(m.geometry);
  m._collGrid = undefined;
  removeCollisionMesh(m);
  for (const child of m.children) child.position.sub(delta);
  entry.origin = (entry.origin || new THREE.Vector3()).add(delta);
  State.requestRender();
}

// Put the origin at localPoint (in the object's current local frame)
// without moving the object in the world.
export function setObjectOrigin(entry, localPoint) {
  if (!canSetOrigin(entry)) return;
  const m = entry.mesh;
  m.updateMatrix();
  const newPosition = localPoint.clone().applyMatrix4(m.matrix);
  shiftObjectGeometry(entry, localPoint);
  m.position.copy(newPosition);
  // Its pose moved with the origin, but it did not move: a group it is
  // locked into must not follow.
  entry._lockPose = null;
}

// Origin edit mode: the object's gizmo is swapped for a bare axes marker
// at its origin; dropping the marker moves the origin there and leaves the
// object where it is.
let _originMarker = null;
let _originEditEntry = null;

function _onOriginDrag(e) {
  if (e.value || !_originEditEntry) return;
  const entry = _originEditEntry;
  const p = entry.mesh.worldToLocal(_originMarker.position.clone());
  setObjectOrigin(entry, p);
  syncSTLNumericInputs(entry);
}

export function isOriginEditing() { return !!_originEditEntry; }

export function setOriginEditMode(on) {
  const entry = State.selectedSTL;
  const ctrl = State.stlTransformControls;
  const btn = document.getElementById('stlOriginEdit');
  if (on && entry && canSetOrigin(entry)) {
    if (!_originMarker) {
      _originMarker = new THREE.AxesHelper(0.08);
      _originMarker.material.depthTest = false;
      _originMarker.renderOrder = 3;
      ctrl.addEventListener('dragging-changed', _onOriginDrag);
    }
    entry.mesh.updateWorldMatrix(true, false);
    entry.mesh.matrixWorld.decompose(_originMarker.position, _originMarker.quaternion, new THREE.Vector3());
    State.scene.add(_originMarker);
    _originEditEntry = entry;
    setSTLTransformMode('translate');
    ctrl.attach(_originMarker);
  } else if (_originEditEntry) {
    State.scene.remove(_originMarker);
    _originEditEntry = null;
    if (entry) ctrl.attach(entry.mesh); else ctrl.detach();
  }
  if (btn) btn.classList.toggle('active', !!_originEditEntry);
  State.requestRender();
}

// Where a preset puts the origin, in the object's current local frame:
// 'centre' of its bounding box, 'base' (the centre of the box's lowest
// face in the world), or 'file' (where the file put it).
export function originPresetPoint(entry, preset) {
  const m = entry.mesh;
  if (preset === 'file') return entry.origin ? entry.origin.clone().negate() : new THREE.Vector3();
  m.updateWorldMatrix(true, false);
  const box = new THREE.Box3().setFromObject(m, true);
  const p = box.getCenter(new THREE.Vector3());
  if (preset === 'base') p.y = box.min.y;
  return m.worldToLocal(p);
}

// ============================================================
// Internal geometry helpers
// ============================================================
export function _mergeObject3D(object3D) {
  const chunks = [];
  const colorChunks = [];
  let totalVerts = 0;
  let hasNonWhite = false;
  object3D.updateWorldMatrix(true, true);
  object3D.traverse(child => {
    if (!child.isMesh || !child.geometry) return;
    let geo = child.geometry.clone();
    child.updateWorldMatrix(true, false);
    geo.applyMatrix4(child.matrixWorld);
    if (geo.index) geo = geo.toNonIndexed();
    const pos = geo.getAttribute('position');
    if (!pos || pos.count === 0) return;
    const arr = new Float32Array(pos.count * 3);
    for (let i = 0; i < pos.count; i++) {
      arr[i * 3]     = pos.getX(i);
      arr[i * 3 + 1] = pos.getY(i);
      arr[i * 3 + 2] = pos.getZ(i);
    }
    chunks.push(arr);

    const colors = new Float32Array(pos.count * 3);
    const existingColors = geo.getAttribute('color');
    if (existingColors) {
      for (let i = 0; i < pos.count; i++) {
        colors[i * 3]     = existingColors.getX(i);
        colors[i * 3 + 1] = existingColors.getY(i);
        colors[i * 3 + 2] = existingColors.getZ(i);
      }
      hasNonWhite = true;
    } else {
      const mat = child.material;
      const c = (mat && mat.color) ? mat.color : new THREE.Color(1, 1, 1);
      if (c.r < 0.99 || c.g < 0.99 || c.b < 0.99) hasNonWhite = true;
      for (let i = 0; i < pos.count; i++) {
        colors[i * 3]     = c.r;
        colors[i * 3 + 1] = c.g;
        colors[i * 3 + 2] = c.b;
      }
    }
    colorChunks.push(colors);

    totalVerts += pos.count;
  });
  const merged = new THREE.BufferGeometry();
  if (totalVerts > 0) {
    const positions = new Float32Array(totalVerts * 3);
    let offset = 0;
    for (const chunk of chunks) {
      positions.set(chunk, offset);
      offset += chunk.length;
    }
    merged.setAttribute('position', new THREE.BufferAttribute(positions, 3));

    if (hasNonWhite) {
      const colorsArr = new Float32Array(totalVerts * 3);
      let cOffset = 0;
      for (const cc of colorChunks) {
        colorsArr.set(cc, cOffset);
        cOffset += cc.length;
      }
      merged.setAttribute('color', new THREE.BufferAttribute(colorsArr, 3));
    }
  }
  merged.computeVertexNormals();
  return merged;
}

export function _isPLYPointCloud(buffer) {
  const header = new TextDecoder().decode(new Uint8Array(buffer, 0, Math.min(4096, buffer.byteLength)));
  const faceMatch = header.match(/element\s+face\s+(\d+)/);
  if (!faceMatch) return true;
  return parseInt(faceMatch[1], 10) === 0;
}

export function _isPLYGaussianSplat(buffer) {
  const header = new TextDecoder().decode(new Uint8Array(buffer, 0, Math.min(4096, buffer.byteLength)));
  return header.includes('f_dc_0') || header.includes('rot_0') || header.includes('scale_0');
}

export const DEFAULT_POINT_SIZE = 0.003;

const _pointTextures = {};
function _getPointTexture(shape) {
  if (shape !== 'round' && shape !== 'soft') return null;
  if (typeof document.createElement !== 'function') return null;   // no page (headless)
  if (!_pointTextures[shape]) {
    const c = document.createElement('canvas');
    c.width = c.height = 64;
    const ctx = c.getContext('2d');
    if (shape === 'soft') {
      const g = ctx.createRadialGradient(32, 32, 0, 32, 32, 31);
      g.addColorStop(0, 'rgba(255,255,255,1)');
      g.addColorStop(0.5, 'rgba(255,255,255,0.55)');
      g.addColorStop(1, 'rgba(255,255,255,0)');
      ctx.fillStyle = g;
      ctx.fillRect(0, 0, 64, 64);
    } else {
      ctx.fillStyle = '#fff';
      ctx.beginPath();
      ctx.arc(32, 32, 31, 0, Math.PI * 2);
      ctx.fill();
    }
    _pointTextures[shape] = new THREE.CanvasTexture(c);
  }
  return _pointTextures[shape];
}

export function applyPointCloudSettings(entry) {
  if (!entry || !entry.isPointCloud) return;
  const mat = entry.mesh.material;
  const shape = entry.pointShape || 'square';
  mat.size = entry.pointSize ?? DEFAULT_POINT_SIZE;
  mat.map = _getPointTexture(shape);
  if (shape === 'round') {
    // alphaTest must stay below the material opacity or every fragment is discarded.
    mat.alphaTest = Math.min(0.5, (entry.opacity ?? 1) * 0.5);
    mat.depthWrite = true;
  } else if (shape === 'soft') {
    // No depth write: the transparent fringe of nearer points would otherwise
    // punch square holes into points behind them.
    mat.alphaTest = 0.01;
    mat.depthWrite = false;
  } else {
    mat.alphaTest = 0;
    mat.depthWrite = true;
  }
  mat.needsUpdate = true;
  State.requestRender();
}

// Z-up import convention: STL/OBJ/PLY/splat files are treated as Z-up
// (CAD/LIDAR convention) and rotated -90° about X into the Y-up scene on
// fresh import. GLB is excluded (glTF mandates Y-up). Restore/duplicate
// paths pass explicit transforms, which already include this rotation.
const ZUP_TO_YUP_X = -Math.PI / 2;

// A point cloud with no page attached: Points, transforms, and its entry in
// State.importedSTLs (parented if the transforms say so). Shared by the
// viewer and the headless engine.
export function createPointsEntry(geometry, buffer, name, color, stlId, transforms, fileName = null, zUp = false) {
  const hasVertexColors = geometry.hasAttribute('color');
  const matColor = hasVertexColors ? 0xffffff : color;
  const material = new THREE.PointsMaterial({
    color: matColor, size: DEFAULT_POINT_SIZE, sizeAttenuation: true,
    vertexColors: hasVertexColors,
    transparent: true, opacity: 0.9,
  });
  const points = new THREE.Points(geometry, material);

  if (transforms) {
    points.position.set(...transforms.position);
    points.rotation.set(...transforms.rotation);
    points.scale.set(...transforms.scale);
    points.visible = transforms.visible;
  } else if (zUp) {
    points.rotation.x = ZUP_TO_YUP_X;
  }

  State.scene.add(points);
  const entry = { mesh: points, label: null, name, color: matColor, opacity: material.opacity, stlId, _buffer: buffer, fileType: 'ply', isPointCloud: true, pointSize: DEFAULT_POINT_SIZE, pointShape: 'square', parentLink: null, importScale: points.scale.clone(), _fileName: fileName || null };
  State.importedSTLs.push(entry);
  State.setStlColorIdx(Math.max(State.stlColorIdx, stlColors.indexOf(color) + 1));

  if (transforms && transforms.parentLink) {
    setSTLParent(entry, transforms.parentLink, true);
  }
  return entry;
}

export function _addPointsToScene(geometry, buffer, name, color, stlId, transforms, fileName = null, zUp = false) {
  const entry = createPointsEntry(geometry, buffer, name, color, stlId, transforms, fileName, zUp);
  const points = entry.mesh;

  const box = new THREE.Box3().setFromObject(points);
  const div = document.createElement('div');
  div.className = 'mesh-label';
  div.textContent = name;
  const label = new CSS2DObject(div);
  label.visible = State.labelsOn;
  const center = box.getCenter(new THREE.Vector3());
  points.worldToLocal(center);
  label.position.copy(center);
  points.add(label);
  entry.label = label;

  addSTLListItem(entry);
  State.requestRender();
  return entry;
}

// The positions an object's collision check uses, in its local frame: a
// point cloud's own points, or the points extracted from a PLY splat. Null
// for anything else (meshes, and splats the viewer does not check).
export function collisionPositions(entry) {
  const pts = entry.isPointCloud ? entry.mesh : entry.isSplat ? entry._collisionPoints : null;
  const pos = pts && pts.geometry.getAttribute('position');
  return pos ? pos.array : null;
}

// A mesh object's triangles as a vertex list, three vertices per triangle
// (float32, x y z, in its local frame), or null for a point cloud or splat.
// Triangles rather than bare vertices, so a fit that splits the mesh can
// keep each triangle whole.
export function meshVertexPositions(entry) {
  if (entry.isPointCloud || entry.isSplat || !entry.mesh.isMesh) return null;
  const geometry = entry.mesh.geometry;
  const pos = geometry.getAttribute('position');
  if (!pos) return null;
  const index = geometry.index;
  if (!index && !pos.isInterleavedBufferAttribute && pos.itemSize === 3 && pos.array instanceof Float32Array) {
    return pos.array;
  }
  const n = index ? index.count : pos.count;
  const out = new Float32Array(n * 3);
  for (let k = 0; k < n; k++) {
    const i = index ? index.getX(k) : k;
    out[3 * k] = pos.getX(i); out[3 * k + 1] = pos.getY(i); out[3 * k + 2] = pos.getZ(i);
  }
  return out;
}

// The object itself, with no page attached: mesh, BVH, transforms, and its
// entry in State.importedSTLs (parented if the transforms say so). Shared
// by the viewer and the headless engine.
export function createMeshEntry(geometry, buffer, fileType, name, color, stlId, transforms, zUp = false) {
  geometry.boundsTree = new MeshBVH(geometry);

  const hasVertexColors = geometry.hasAttribute('color');
  const material = new THREE.MeshStandardMaterial({
    color: hasVertexColors ? 0xffffff : color,
    metalness: 0.3, roughness: 0.6,
    transparent: true, opacity: 0.85,
    vertexColors: hasVertexColors,
  });
  const mesh = new THREE.Mesh(geometry, material);
  mesh.castShadow = true;
  mesh.receiveShadow = true;

  if (transforms) {
    mesh.position.set(...transforms.position);
    mesh.rotation.set(...transforms.rotation);
    mesh.scale.set(...transforms.scale);
    mesh.visible = transforms.visible;
  } else {
    if (zUp && fileType !== 'glb') mesh.rotation.x = ZUP_TO_YUP_X;
    const box = new THREE.Box3().setFromObject(mesh);
    const size = box.getSize(new THREE.Vector3());
    if (size.length() > 1) mesh.scale.setScalar(0.001);
  }

  State.scene.add(mesh);
  const entry = { mesh, label: null, name, color, opacity: material.opacity, stlId, _buffer: buffer, fileType, parentLink: null, importScale: mesh.scale.clone() };
  State.importedSTLs.push(entry);
  State.setStlColorIdx(Math.max(State.stlColorIdx, stlColors.indexOf(color) + 1));

  if (transforms && transforms.parentLink) {
    setSTLParent(entry, transforms.parentLink, true);
  }
  return entry;
}

export function _addMeshToScene(geometry, buffer, fileType, name, color, stlId, transforms, zUp = false) {
  const entry = createMeshEntry(geometry, buffer, fileType, name, color, stlId, transforms, zUp);
  const mesh = entry.mesh;

  const box = new THREE.Box3().setFromObject(mesh);
  const div = document.createElement('div');
  div.className = 'mesh-label';
  div.textContent = name;
  const label = new CSS2DObject(div);
  label.visible = State.labelsOn;
  const center = box.getCenter(new THREE.Vector3());
  mesh.worldToLocal(center);
  label.position.copy(center);
  mesh.add(label);
  entry.label = label;

  addSTLListItem(entry);
  State.requestRender();
  return entry;
}

export function createSTLFromBuffer(buffer, name, color, stlId, transforms, zUp = false) {
  const geometry = stlLoader.parse(buffer);
  geometry.computeVertexNormals();
  return _addMeshToScene(geometry, buffer, 'stl', name, color, stlId, transforms, zUp);
}

// ============================================================
// File loaders (wired to input events in main.js)
// ============================================================
export function loadSTLFile(file) {
  const reader = new FileReader();
  reader.onload = (e) => {
    const buffer = e.target.result;
    const baseName = file.name.replace(/\.stl$/i, '');
    const color = nextColor();
    const stlId = Date.now() + '_' + Math.random().toString(36).slice(2, 8);
    createSTLFromBuffer(buffer, baseName, color, stlId, null, true);
  };
  reader.readAsArrayBuffer(file);
}

export function loadOBJFile(file, mtlFile) {
  const readText = f => new Promise(resolve => {
    const r = new FileReader();
    r.onload = e => resolve(e.target.result);
    r.readAsText(f);
  });

  const doLoad = async () => {
    const text = await readText(file);
    const loader = new OBJLoader();

    if (mtlFile) {
      const mtlText = await readText(mtlFile);
      const mtlLoader = new MTLLoader();
      const materials = mtlLoader.parse(mtlText);
      materials.preload();
      loader.setMaterials(materials);
    }

    const group = loader.parse(text);
    const geometry = _mergeObject3D(group);
    const buffer = new TextEncoder().encode(text).buffer;
    const baseName = file.name.replace(/\.obj$/i, '');
    const color = nextColor();
    const stlId = Date.now() + '_' + Math.random().toString(36).slice(2, 8);
    _addMeshToScene(geometry, buffer, 'obj', baseName, color, stlId, null, true);
  };
  doLoad();
}

// Ask server.py where an imported splat/point-cloud file lives on disk, so a
// saved scene can record its absolute path. Silent no-op without the server.
function _learnSourcePath(entry, file) {
  if (!entry) return;
  locateSourcePath(file).then((path) => {
    entry._sourcePath = path;
    if (path) console.log('[Import] Source path:', path);
    else console.warn('[Import] Could not find the absolute path of', file.name,
      '— the scene will only record its name (run server.py, check --search-root)');
  });
}

export async function loadPLYFile(file) {
  // PLY can be a mesh, a point cloud or a Gaussian splat; which one is only
  // known once the header is read, but all three can be large, so show
  // progress from the start.
  const status = beginLoad(file.name, file.size);
  try {
    const buffer = await readFileWithProgress(file, status);
    const baseName = file.name.replace(/\.ply$/i, '');
    const color = nextColor();
    const stlId = Date.now() + '_' + Math.random().toString(36).slice(2, 8);
    if (_isPLYGaussianSplat(buffer)) {
      status.update('Extracting splat points…');
      await nextPaint();
      const entry = _addSplatToScene(buffer, 'ply', baseName, color, stlId, null, file.name, true, status);
      _learnSourcePath(entry, file);
      return;                                  // splat reports its own completion
    }
    const isCloud = _isPLYPointCloud(buffer);
    status.update(isCloud ? 'Parsing point cloud…' : 'Parsing mesh…');
    await nextPaint();
    const geometry = plyLoader.parse(buffer);
    if (isCloud) {
      _learnSourcePath(_addPointsToScene(geometry, buffer, baseName, color, stlId, null, file.name, true), file);
      const n = geometry.getAttribute('position')?.count ?? 0;
      status.done(`Loaded ${n.toLocaleString()} points`);
    } else {
      geometry.computeVertexNormals();
      _addMeshToScene(geometry, buffer, 'ply', baseName, color, stlId, null, true);
      status.done();
    }
  } catch (err) {
    console.error('[PLY] Failed to load', file.name, err);
    status.fail(`Failed: ${err?.message || err}`);
  }
}

export async function loadGLBFile(file) {
  const buffer = await file.arrayBuffer();
  const baseName = file.name.replace(/\.(glb|gltf)$/i, '');
  const color = nextColor();
  const stlId = Date.now() + '_' + Math.random().toString(36).slice(2, 8);
  try {
    const gltf = await new Promise((resolve, reject) =>
      gltfImportLoader.parse(buffer, '', resolve, reject));
    const geometry = _mergeObject3D(gltf.scene);
    _addMeshToScene(geometry, buffer, 'glb', baseName, color, stlId, null);
  } catch (err) {
    console.error('GLB load error:', err);
    alert(`Failed to load GLB/GLTF file: ${err.message}`);
  }
}

// ============================================================
// Gaussian Splat loading (.splat, .ksplat, .spz)
// ============================================================
const _splatFormatMap = {
  'splat':  SceneFormat.Splat,
  'ksplat': SceneFormat.KSplat,
  'spz':    SceneFormat.Spz,
  'ply':    SceneFormat.Ply,
};

// ── Foreground clip for splats (ortho cutaway) ──────────────
// The gaussian-splats-3d vertex shader already computes the eye-space
// splat centre (`viewCenter`). We inject a discard so any splat closer
// to the camera than `foregroundClipDist` (world metres) is dropped,
// letting the interior of a scan be seen in orthographic mode. Only the
// splat material is patched, so meshes/robots are never clipped.
function _patchSplatClipMaterial(material) {
  if (!material || material.userData._fgClipPatched) return;
  if (!material.vertexShader || !material.vertexShader.includes('uniform float orthoZoom;')) return;

  material.vertexShader = material.vertexShader
    .replace(
      'uniform float orthoZoom;',
      'uniform float orthoZoom;\nuniform float foregroundClipDist;'
    )
    .replace(
      'vec4 viewCenter = transformModelViewMatrix * vec4(splatCenter, 1.0);',
      'vec4 viewCenter = transformModelViewMatrix * vec4(splatCenter, 1.0);\n' +
      '            if (foregroundClipDist > 0.0 && -viewCenter.z < foregroundClipDist) {\n' +
      '                gl_Position = vec4(0.0, 0.0, 2.0, 1.0);\n' +
      '                return;\n' +
      '            }'
    );

  material.uniforms.foregroundClipDist = { value: 0.0 };
  material.userData._fgClipPatched = true;
  material.needsUpdate = true;
}

// ── Visibility clip box (non-destructive) ───────────────────
// An *oriented* box (so it can be translated, rotated and scaled) that
// hides point-cloud / splat geometry either inside or outside it, letting
// the internal structure of a scan be inspected without deleting anything.
// The box is a unit cube ([-0.5,0.5]³) placed by a world matrix; the
// inverse of that matrix maps any world point into box-local space, where
// the test is just |xyz| ≤ 0.5. Point-cloud materials share these uniforms
// so every cloud updates live; splats are pushed per-frame from
// updateSplatClip() (their raw shader has no modelMatrix, so the matrix is
// composed per splat). Robot/device meshes are never clipped.
const _boxClipUniforms = {
  uBoxClipEnabled: { value: false },
  uBoxClipInv:     { value: new THREE.Matrix4() },  // world → box-local
  uBoxClipMode:    { value: 1.0 },                  // 1 = show inside, 0 = show outside
};
let _boxClipEnabled = false, _boxClipMode = 1.0;
const _boxClipInv = new THREE.Matrix4();
const _boxClipSplatMat = new THREE.Matrix4();

// Update the active clip box. opts: { enabled, mode:'inside'|'outside',
// matrix:number[16] } — matrix is the unit-cube box's world matrix (column
// major, e.g. box.matrixWorld.elements). Call with { enabled:false } to clear.
export function setVisibilityClip(opts = {}) {
  if ('enabled' in opts) _boxClipEnabled = !!opts.enabled;
  if (opts.mode) _boxClipMode = opts.mode === 'outside' ? 0.0 : 1.0;
  if (opts.matrix) _boxClipInv.fromArray(opts.matrix).invert();
  _boxClipUniforms.uBoxClipEnabled.value = _boxClipEnabled;
  _boxClipUniforms.uBoxClipMode.value = _boxClipMode;
  _boxClipUniforms.uBoxClipInv.value.copy(_boxClipInv);
  State.requestRender();
}

// Box clip for splats. splatCenter is in the splat mesh's model space, so the
// uniform matrix supplied per-frame is (worldToBox · splatModelMatrix), taking
// splatCenter straight into box-local space.
function _patchSplatBoxClip(material) {
  if (!material || material.userData._boxClipPatched) return;
  if (!material.vertexShader || !material.vertexShader.includes('uniform float orthoZoom;')) return;
  if (!material.vertexShader.includes('vec4 viewCenter = transformModelViewMatrix * vec4(splatCenter, 1.0);')) return;

  material.vertexShader = material.vertexShader
    .replace('uniform float orthoZoom;',
      'uniform float orthoZoom;\nuniform bool uBoxClipEnabled;\nuniform mat4 uBoxClipInv;\nuniform float uBoxClipMode;')
    .replace('vec4 viewCenter = transformModelViewMatrix * vec4(splatCenter, 1.0);',
      'if (uBoxClipEnabled) {\n'
      + '    vec3 _l = (uBoxClipInv * vec4(splatCenter, 1.0)).xyz;\n'
      + '    bool _in = all(lessThanEqual(abs(_l), vec3(0.5)));\n'
      + '    if ((uBoxClipMode > 0.5) ? !_in : _in) { gl_Position = vec4(0.0, 0.0, 2.0, 1.0); return; }\n'
      + '}\n'
      + '            vec4 viewCenter = transformModelViewMatrix * vec4(splatCenter, 1.0);');

  material.uniforms.uBoxClipEnabled = { value: false };
  material.uniforms.uBoxClipInv = { value: new THREE.Matrix4() };
  material.uniforms.uBoxClipMode = { value: 1.0 };
  material.userData._boxClipPatched = true;
  material.needsUpdate = true;
}

// ── Colour tint + opacity for splats ────────────────────────
// The splat fragment shader outputs `gl_FragColor = vec4(color.rgb, opacity)`.
// We multiply the colour by a tint (white = no change) and scale the alpha by
// an opacity factor, so splats get the same colour/transparency controls as
// meshes and point clouds. Both known render-mode shader variants are handled.
function _patchSplatAppearanceMaterial(material) {
  if (!material || material.userData._appearancePatched) return;
  const fs = material.fragmentShader;
  if (!fs) return;

  const patched = fs
    .replace('gl_FragColor = vec4(color.rgb, opacity);',
             'gl_FragColor = vec4(color.rgb * splatTint, opacity * splatOpacity);')
    .replace('gl_FragColor = vec4(vColor.rgb, w);',
             'gl_FragColor = vec4(vColor.rgb * splatTint, w * splatOpacity);');
  if (patched === fs) return; // output line not found — leave material untouched

  const decl = 'uniform vec3 splatTint;\nuniform float splatOpacity;\n';
  material.fragmentShader = patched.includes('void main')
    ? patched.replace('void main', decl + 'void main')
    : decl + patched;

  material.uniforms.splatTint = material.uniforms.splatTint || { value: new THREE.Color(1, 1, 1) };
  material.uniforms.splatOpacity = material.uniforms.splatOpacity || { value: 1.0 };
  material.userData._appearancePatched = true;
  material.needsUpdate = true;
}

// Push the current clip distance into every loaded splat's material.
// Called once per drawn frame from the animate loop. The clip is by
// eye-space depth, so it works the same in perspective and orthographic
// views. The distance is derived from the orbit radius so the slider
// feels scale-independent: fraction 0.5 clips up to the orbit target
// (the front half).
export function updateSplatClip() {
  const splats = State.importedSTLs.filter(s => s.isSplat);

  // The clip slider is only relevant while a splat is loaded. Both adding
  // and removing a splat request a render, so toggling visibility here
  // (before the early-out) keeps it in sync for every code path.
  const row = document.getElementById('splatClipRow');
  if (row) row.style.display = splats.length > 0 ? 'flex' : 'none';

  if (splats.length === 0) return;

  let dist = 0;
  if (State.splatClipFraction > 0) {
    const radius = State.activeCamera.position.distanceTo(State.orbitControls.target);
    dist = State.splatClipFraction * 2 * radius;
  }

  for (const s of splats) {
    const mesh = s._splatViewer && s._splatViewer.splatMesh;
    const mat = mesh && mesh.material;
    // Before the splat scene finishes loading, SplatMesh carries a
    // placeholder MeshBasicMaterial (no `.uniforms`), so guard both the
    // material and its uniforms before touching them.
    if (!mat || !mat.uniforms) continue;
    _patchSplatClipMaterial(mat);
    _patchSplatAppearanceMaterial(mat);
    _patchSplatBoxClip(mat);
    if (mat.uniforms.uBoxClipEnabled) {
      if (_boxClipEnabled) {
        // splatCenter (splat-local) → world → box-local in one matrix.
        mesh.updateWorldMatrix(true, false);
        _boxClipSplatMat.multiplyMatrices(_boxClipInv, mesh.matrixWorld);
        mat.uniforms.uBoxClipInv.value.copy(_boxClipSplatMat);
        mat.uniforms.uBoxClipMode.value = _boxClipMode;
        mat.uniforms.uBoxClipEnabled.value = true;
      } else {
        mat.uniforms.uBoxClipEnabled.value = false;
      }
    }
    if (mat.uniforms.foregroundClipDist) {
      mat.uniforms.foregroundClipDist.value = dist;
    }
    if (mat.uniforms.splatTint) {
      mat.uniforms.splatTint.value.set(s._splatTint ?? 0xffffff);
    }
    if (mat.uniforms.splatOpacity) {
      mat.uniforms.splatOpacity.value = s.opacity ?? 1;
    }
  }
}

// ── Foreground clip for point clouds ────────────────────────
// Same idea as the splat clip: any point whose eye-space depth is closer
// than `foregroundClipDist` gets its gl_Position pushed outside the clip
// volume, so the interior of a scan can be inspected. PointsMaterial has
// no shader source to edit directly, so the discard is injected with
// onBeforeCompile after <project_vertex> (which defines mvPosition).
//
// The same patch fixes point size under the ortho camera: three.js only
// attenuates for perspective and otherwise treats `size` as pixels, so a
// size in metres became sub-pixel. In ortho the size is scaled by
// projectionMatrix[1][1] (zoom) times tan(fov/2) of the perspective camera,
// which gives the same on-screen size as perspective at the orbit target.
const _pointOrthoSizeUniform = { value: 1.0 };

function _patchPointCloudClipMaterial(material) {
  if (!material || material.userData._fgClipUniform) return;

  const clipUniform = { value: 0.0 };
  material.userData._fgClipUniform = clipUniform;
  material.onBeforeCompile = (shader) => {
    shader.uniforms.foregroundClipDist = clipUniform;
    shader.uniforms.uOrthoSizeScale = _pointOrthoSizeUniform;
    shader.uniforms.uBoxClipEnabled = _boxClipUniforms.uBoxClipEnabled;
    shader.uniforms.uBoxClipInv     = _boxClipUniforms.uBoxClipInv;
    shader.uniforms.uBoxClipMode    = _boxClipUniforms.uBoxClipMode;
    shader.vertexShader = shader.vertexShader
      .replace('void main',
        'uniform float foregroundClipDist;\nuniform float uOrthoSizeScale;\n' +
        'uniform bool uBoxClipEnabled;\nuniform mat4 uBoxClipInv;\nuniform float uBoxClipMode;\n' +
        'void main')
      .replace(
        '#include <project_vertex>',
        '#include <project_vertex>\n' +
        '\tif (uBoxClipEnabled) {\n' +
        '\t\tvec3 _l = (uBoxClipInv * modelMatrix * vec4(transformed, 1.0)).xyz;\n' +
        '\t\tbool _in = all(lessThanEqual(abs(_l), vec3(0.5)));\n' +
        '\t\tif ((uBoxClipMode > 0.5) ? !_in : _in) gl_Position = vec4(0.0, 0.0, 2.0, 1.0);\n' +
        '\t}\n' +
        '\tif (foregroundClipDist > 0.0 && -mvPosition.z < foregroundClipDist) {\n' +
        '\t\tgl_Position = vec4(0.0, 0.0, 2.0, 1.0);\n' +
        '\t}'
      )
      .replace(
        'if ( isPerspective ) gl_PointSize *= ( scale / - mvPosition.z );',
        'if ( isPerspective ) gl_PointSize *= ( scale / - mvPosition.z );\n' +
        '\t\telse gl_PointSize *= scale * projectionMatrix[1][1] * uOrthoSizeScale;'
      );
  };
  // All point clouds share this exact patch, so give them a common program
  // cache key distinct from unpatched PointsMaterials.
  material.customProgramCacheKey = () => 'pcForegroundBoxClip';
  material.needsUpdate = true;
}

// Push the current clip distance into every loaded point cloud's material.
// Called once per drawn frame from the animate loop, alongside
// updateSplatClip(), and uses the same orbit-radius scaling so the two
// sliders feel identical.
export function updatePointCloudClip() {
  const clouds = State.importedSTLs.filter(s => s.isPointCloud);

  const row = document.getElementById('pcClipRow');
  if (row) row.style.display = clouds.length > 0 ? 'flex' : 'none';

  if (clouds.length === 0) return;

  _pointOrthoSizeUniform.value = Math.tan(State.camera.fov * Math.PI / 360);

  let dist = 0;
  if (State.pointCloudClipFraction > 0) {
    const radius = State.activeCamera.position.distanceTo(State.orbitControls.target);
    dist = State.pointCloudClipFraction * 2 * radius;
  }

  for (const c of clouds) {
    const mat = c.mesh && c.mesh.material;
    if (!mat) continue;
    _patchPointCloudClipMaterial(mat);
    mat.userData._fgClipUniform.value = dist;
  }
}

function _parseSplatPLYHeader(buffer) {
  if (!buffer || buffer.byteLength < 100) return null;
  const headerBytes = new Uint8Array(buffer, 0, Math.min(8192, buffer.byteLength));
  const header = new TextDecoder().decode(headerBytes);
  const vertexMatch = header.match(/element vertex (\d+)/);
  if (!vertexMatch) return null;
  const vertexCount = parseInt(vertexMatch[1], 10);

  const props = [];
  for (const line of header.split('\n')) {
    const m = line.match(/^property (\w+) (\w+)/);
    if (m) props.push({ type: m[1], name: m[2] });
  }
  const bytesPerVertex = props.reduce((s, p) => s + (p.type === 'double' ? 8 : 4), 0);
  const headerEnd = header.indexOf('end_header');
  if (headerEnd < 0) return null;
  const dataOffset = new TextEncoder().encode(header.substring(0, headerEnd) + 'end_header\n').byteLength;

  return { vertexCount, bytesPerVertex, dataOffset };
}

function _estimateSplatBounds(buffer, ext) {
  if (ext !== 'ply') return null;
  const info = _parseSplatPLYHeader(buffer);
  if (!info) return null;
  const { vertexCount, bytesPerVertex, dataOffset } = info;

  const step = Math.max(1, Math.floor(vertexCount / 500));
  const min = [Infinity, Infinity, Infinity];
  const max = [-Infinity, -Infinity, -Infinity];
  const view = new DataView(buffer);
  for (let i = 0; i < vertexCount; i += step) {
    const off = dataOffset + i * bytesPerVertex;
    if (off + 12 > buffer.byteLength) break;
    const x = view.getFloat32(off, true);
    const y = view.getFloat32(off + 4, true);
    const z = view.getFloat32(off + 8, true);
    if (!isFinite(x) || !isFinite(y) || !isFinite(z)) continue;
    if (x < min[0]) min[0] = x; if (x > max[0]) max[0] = x;
    if (y < min[1]) min[1] = y; if (y > max[1]) max[1] = y;
    if (z < min[2]) min[2] = z; if (z > max[2]) max[2] = z;
  }
  if (!isFinite(min[0])) return null;
  return {
    center: [(min[0]+max[0])/2, (min[1]+max[1])/2, (min[2]+max[2])/2],
    size: [max[0]-min[0], max[1]-min[1], max[2]-min[2]],
  };
}

function _extractSplatPointCloud(buffer) {
  const info = _parseSplatPLYHeader(buffer);
  if (!info) return null;
  const { vertexCount, bytesPerVertex, dataOffset } = info;

  const positions = new Float32Array(vertexCount * 3);
  const view = new DataView(buffer);
  for (let i = 0; i < vertexCount; i++) {
    const off = dataOffset + i * bytesPerVertex;
    if (off + 12 > buffer.byteLength) break;
    positions[i * 3]     = view.getFloat32(off, true);
    positions[i * 3 + 1] = view.getFloat32(off + 4, true);
    positions[i * 3 + 2] = view.getFloat32(off + 8, true);
  }

  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
  geometry.computeBoundingBox();
  const material = new THREE.PointsMaterial({ size: 0.001, visible: false });
  const points = new THREE.Points(geometry, material);
  points.visible = false;
  return points;
}

export function _addSplatToScene(buffer, ext, name, color, stlId, transforms, fileName, zUp = false, status = null) {
  const format = _splatFormatMap[ext] ?? SceneFormat.Splat;
  const blob = new Blob([buffer]);
  const blobUrl = URL.createObjectURL(blob);

  const bounds = _estimateSplatBounds(buffer, ext);

  const wrapper = new THREE.Group();
  wrapper.name = 'splat_' + name;

  // The per-frame depth sort dominates splat cost. sharedMemoryForWorkers lets
  // the sort worker run zero-copy via SharedArrayBuffer — but that needs the
  // page to be cross-origin isolated (COOP/COEP headers, set in server.py), so
  // detect it at runtime and fall back gracefully on a plain HTTP load.
  // gpuAcceleratedSort is left off: the library force-disables it in WebXR
  // anyway, and on desktop its transform-feedback path renders nothing on some
  // drivers — so it adds risk with no VR benefit.
  const isolated = (typeof window !== 'undefined' && window.crossOriginIsolated) || false;
  const viewer = new DropInViewer({
    gpuAcceleratedSort: false,
    sharedMemoryForWorkers: isolated,
  });
  wrapper.add(viewer);

  if (transforms) {
    wrapper.position.set(...transforms.position);
    wrapper.rotation.set(...transforms.rotation);
    wrapper.scale.set(...transforms.scale);
    wrapper.visible = transforms.visible;
  } else if (zUp) {
    wrapper.rotation.x = ZUP_TO_YUP_X;
  }

  State.scene.add(wrapper);

  const div = document.createElement('div');
  div.className = 'mesh-label';
  div.textContent = name;
  const label = new CSS2DObject(div);
  label.visible = State.labelsOn;
  label.position.set(0, 0.05, 0);
  wrapper.add(label);

  const collisionPoints = (ext === 'ply') ? _extractSplatPointCloud(buffer) : null;
  if (collisionPoints) wrapper.add(collisionPoints);

  const entry = {
    mesh: wrapper, label, name, color, opacity: 1, stlId, _buffer: buffer,
    fileType: ext, isSplat: true, isPointCloud: false, parentLink: null,
    importScale: wrapper.scale.clone(), _splatViewer: viewer, _blobUrl: blobUrl,
    _collisionPoints: collisionPoints,
    _fileName: fileName || null,
    // Tint (multiplied into the per-splat colour) and opacity are applied via
    // injected shader uniforms in updateSplatClip(). White = original colours.
    _splatTint: 0xffffff,
  };
  State.importedSTLs.push(entry);
  State.setStlColorIdx(Math.max(State.stlColorIdx, stlColors.indexOf(color) + 1));
  addSTLListItem(entry);

  // A splat viewer re-sorts by camera direction and loads progressively,
  // so keep drawing every frame while any splat is present.
  State.setContinuousRender('splat', true);

  viewer.addSplatScene(blobUrl, {
    format,
    splatAlphaRemovalThreshold: 5,
    showLoadingUI: false,
    onProgress: status ? (percent, _label, loaderStatus) => {
      // Downloading = decoding the blob (real fraction); Processing = building
      // the splat buffers and sort structures (no fraction reported).
      if (loaderStatus === 0) status.update('Decoding splats…', percent / 100);
      else if (loaderStatus === 1) status.update('Building splat buffers…');
    } : undefined,
  }).then(() => {
    if (status) {
      const n = collisionPoints?.geometry.getAttribute('position')?.count;
      status.done(n ? `Loaded ${n.toLocaleString()} splats` : 'Loaded');
    }
    if (bounds && !transforms) {
      const sizeLen = Math.sqrt(bounds.size[0]**2 + bounds.size[1]**2 + bounds.size[2]**2);
      if (sizeLen > 100) {
        wrapper.scale.setScalar(0.001);
        entry.importScale.copy(wrapper.scale);
      }
      // Label position is in wrapper-local space: with the zUp rotation the
      // data axes pass through unchanged; unrotated wrappers keep the old
      // Y/Z display swap.
      if (zUp) {
        label.position.set(
          bounds.center[0] * wrapper.scale.x,
          bounds.center[1] * wrapper.scale.y,
          bounds.center[2] * wrapper.scale.z
        );
      } else {
        label.position.set(
          bounds.center[0] * wrapper.scale.x,
          bounds.center[2] * wrapper.scale.y,
          bounds.center[1] * wrapper.scale.z
        );
      }
    }
    State.requestRender();
  }).catch((err) => {
    console.error('[Splat] Failed to load', name, err);
    if (status) status.fail(`Failed: ${err?.message || err}`);
  });

  if (transforms && transforms.parentLink) {
    setSTLParent(entry, transforms.parentLink, true);
  }
  State.requestRender();
  return entry;
}

export async function loadSplatFile(file) {
  const status = beginLoad(file.name, file.size);
  try {
    const buffer = await readFileWithProgress(file, status);
    const ext = file.name.split('.').pop().toLowerCase();
    const baseName = file.name.replace(/\.(splat|ksplat|spz)$/i, '');
    const color = nextColor();
    const stlId = Date.now() + '_' + Math.random().toString(36).slice(2, 8);
    status.update('Preparing splat…');
    await nextPaint();
    _learnSourcePath(_addSplatToScene(buffer, ext, baseName, color, stlId, null, file.name, true, status), file);
  } catch (err) {
    console.error('[Splat] Failed to load', file.name, err);
    status.fail(`Failed: ${err?.message || err}`);
  }
}

// ============================================================
// Primitive creation
// ============================================================
function geometryToSTLBuffer(geometry) {
  const pos = geometry.getAttribute('position');
  const idx = geometry.getIndex();
  const triCount = idx ? idx.count / 3 : pos.count / 3;
  const bufLen = 84 + triCount * 50;
  const buf = new ArrayBuffer(bufLen);
  const view = new DataView(buf);
  view.setUint32(80, triCount, true);
  let offset = 84;
  const vA = new THREE.Vector3(), vB = new THREE.Vector3(), vC = new THREE.Vector3();
  const cb = new THREE.Vector3(), ab = new THREE.Vector3();
  for (let i = 0; i < triCount; i++) {
    const a = idx ? idx.getX(i * 3)     : i * 3;
    const b = idx ? idx.getX(i * 3 + 1) : i * 3 + 1;
    const c = idx ? idx.getX(i * 3 + 2) : i * 3 + 2;
    vA.fromBufferAttribute(pos, a);
    vB.fromBufferAttribute(pos, b);
    vC.fromBufferAttribute(pos, c);
    cb.subVectors(vC, vB); ab.subVectors(vA, vB); cb.cross(ab).normalize();
    view.setFloat32(offset, cb.x, true); offset += 4;
    view.setFloat32(offset, cb.y, true); offset += 4;
    view.setFloat32(offset, cb.z, true); offset += 4;
    for (const v of [vA, vB, vC]) {
      view.setFloat32(offset, v.x, true); offset += 4;
      view.setFloat32(offset, v.y, true); offset += 4;
      view.setFloat32(offset, v.z, true); offset += 4;
    }
    view.setUint16(offset, 0, true); offset += 2;
  }
  return buf;
}

// A primitive as the STL buffer the viewer stores it as (so it saves and
// restores like any imported mesh), with its default name.
// Three.js closes a cone's tip with zero-area triangles; they would be
// stored and collision-tested for nothing.
function dropDegenerateTriangles(geometry) {
  const pos = geometry.getAttribute('position');
  const a = new THREE.Vector3(), b = new THREE.Vector3(), c = new THREE.Vector3();
  const kept = [];
  for (let i = 0; i < pos.count; i += 3) {
    a.fromBufferAttribute(pos, i); b.fromBufferAttribute(pos, i + 1); c.fromBufferAttribute(pos, i + 2);
    if (c.sub(a).cross(b.sub(a)).lengthSq() > 1e-20) kept.push(i);
  }
  if (kept.length * 3 === pos.count) return geometry;
  const out = new THREE.BufferGeometry();
  const arr = new Float32Array(kept.length * 9);
  kept.forEach((i, k) => arr.set(pos.array.subarray(i * 3, i * 3 + 9), k * 9));
  out.setAttribute('position', new THREE.BufferAttribute(arr, 3));
  geometry.dispose();
  return out;
}

export const PRIMITIVE_TYPES = ['cube', 'sphere', 'icosphere', 'cylinder', 'cone'];
export const DEFAULT_PRIMITIVE_SEGMENTS = 24;

// `segments` is the resolution of the round shapes: the number of segments
// around the equator (sphere, cylinder, cone) or, for the icosphere, the
// subdivision that gives about as many (5 per level, plus the base 5).
// A cube is flat and ignores it.
export function primitiveSTLBuffer(type, segments = DEFAULT_PRIMITIVE_SEGMENTS) {
  const size = 0.05;
  const n = Math.round(THREE.MathUtils.clamp(segments || DEFAULT_PRIMITIVE_SEGMENTS, 3, 256));
  let geometry;
  let name;
  if (type === 'cube') {
    geometry = new THREE.BoxGeometry(size, size, size);
    name = 'Cube';
  } else if (type === 'sphere') {
    geometry = new THREE.SphereGeometry(size / 2, n, Math.max(2, Math.round(n * 2 / 3)));
    name = 'Sphere';
  } else if (type === 'icosphere') {
    geometry = new THREE.IcosahedronGeometry(size / 2, Math.max(0, Math.round(n / 5) - 1));
    name = 'Icosphere';
  } else if (type === 'cone') {
    geometry = new THREE.ConeGeometry(size / 2, size, n);
    name = 'Cone';
  } else {
    geometry = new THREE.CylinderGeometry(size / 2, size / 2, size, n);
    name = 'Cylinder';
  }
  const nonIndexed = dropDegenerateTriangles(geometry.index ? geometry.toNonIndexed() : geometry);
  const buffer = geometryToSTLBuffer(nonIndexed);
  geometry.dispose();
  nonIndexed.dispose();
  return { buffer, name };
}

export function addPrimitive(type, segments) {
  const { buffer, name } = primitiveSTLBuffer(type, segments);
  const color = nextColor();
  const stlId = Date.now() + '_' + Math.random().toString(36).slice(2, 8);
  createSTLFromBuffer(buffer, name, color, stlId, null);
}

// ============================================================
// Duplicate an imported object
// ============================================================
export async function duplicateSTL(srcEntry) {
  const m = srcEntry.mesh;
  const stlId = Date.now() + '_' + Math.random().toString(36).slice(2, 8);
  const name = srcEntry.name + ' copy';
  const color = srcEntry.color;
  const transforms = {
    position: [m.position.x + 0.02, m.position.y, m.position.z],
    rotation: [m.rotation.x, m.rotation.y, m.rotation.z],
    scale: [m.scale.x, m.scale.y, m.scale.z],
    visible: m.visible,
    parentLink: srcEntry.parentLink || null,
  };

  let newEntry;
  const ft = srcEntry.fileType || 'stl';
  if (srcEntry.isSplat) {
    newEntry = _addSplatToScene(srcEntry._buffer, ft, name, color, stlId, transforms, srcEntry._fileName);
  } else if (ft === 'stl') {
    newEntry = createSTLFromBuffer(srcEntry._buffer, name, color, stlId, transforms);
  } else if (ft === 'ply' && srcEntry.isPointCloud) {
    const geometry = plyLoader.parse(srcEntry._buffer);
    newEntry = _addPointsToScene(geometry, srcEntry._buffer, name, color, stlId, transforms, srcEntry._fileName);
  } else if (ft === 'ply') {
    const geometry = plyLoader.parse(srcEntry._buffer);
    geometry.computeVertexNormals();
    newEntry = _addMeshToScene(geometry, srcEntry._buffer, 'ply', name, color, stlId, transforms);
  } else if (ft === 'obj') {
    const text = new TextDecoder().decode(srcEntry._buffer);
    const group = objLoader.parse(text);
    const geometry = _mergeObject3D(group);
    newEntry = _addMeshToScene(geometry, srcEntry._buffer, 'obj', name, color, stlId, transforms);
  } else if (ft === 'glb') {
    try {
      const gltf = await new Promise((resolve, reject) =>
        gltfImportLoader.parse(srcEntry._buffer, '', resolve, reject));
      const geometry = _mergeObject3D(gltf.scene);
      newEntry = _addMeshToScene(geometry, srcEntry._buffer, 'glb', name, color, stlId, transforms);
    } catch (e) {
      console.warn('Failed to duplicate GLB mesh:', name, e);
      return;
    }
  } else if (_splatFormatMap[ft] && ft !== 'ply') {
    newEntry = _addSplatToScene(srcEntry._buffer, ft, name, color, stlId, transforms, srcEntry._fileName);
  }
  // Copy opacity from source
  if (newEntry && !newEntry.isSplat) {
    newEntry.opacity = srcEntry.opacity;
    newEntry.mesh.material.opacity = srcEntry.opacity;
  }
  if (newEntry && srcEntry.origin) shiftObjectGeometry(newEntry, srcEntry.origin);
  if (newEntry && srcEntry._sourcePath) newEntry._sourcePath = srcEntry._sourcePath;
  if (newEntry && newEntry.isPointCloud) {
    newEntry.pointSize = srcEntry.pointSize ?? DEFAULT_POINT_SIZE;
    newEntry.pointShape = srcEntry.pointShape || 'square';
    applyPointCloudSettings(newEntry);
  }
}

// ============================================================
// STL list UI
// ============================================================

// Repaint a row's eye from the live scene state. The row is built once, and
// its eye was only ever updated by its own click handler, so anything else
// that moved entry.mesh.visible left the eye lying: a scene restore applies
// saved visibility after the row exists, so an asset saved hidden came back
// with a lit eye, and the WebSocket setObject command changed visibility
// with no UI update at all.
export function syncSTLVisibility(entry) {
  if (entry._visBtn) entry._visBtn.style.opacity = entry.mesh.visible ? 1 : 0.3;
  if (entry._splatToggleBtn && entry._splatViewer) {
    entry._splatToggleBtn.style.opacity = entry._splatViewer.visible ? 1 : 0.3;
  }
}

export function addSTLListItem(entry) {
  const list = document.getElementById('stl-list');
  const item = document.createElement('div');
  item.className = 'stl-item';

  const colorSwatch = document.createElement('input');
  colorSwatch.type = 'color';
  colorSwatch.className = 'stl-color';
  colorSwatch.value = '#' + new THREE.Color(entry.isSplat ? (entry._splatTint ?? 0xffffff) : entry.color).getHexString();
  colorSwatch.title = entry.isSplat ? 'Tint colour (white = original)' : 'Change color';
  if (entry.isSplat) {
    // Splats keep their own per-point colours; the swatch tints them (multiply).
    colorSwatch.addEventListener('input', () => {
      entry._splatTint = new THREE.Color(colorSwatch.value).getHex();
      State.requestRender();
    });
  } else {
    colorSwatch.addEventListener('input', () => {
      entry.mesh.material.color.set(colorSwatch.value);
      entry.color = entry.mesh.material.color.getHex();
    });
  }

  const alphaSlider = document.createElement('input');
  alphaSlider.type = 'range';
  alphaSlider.className = 'stl-alpha';
  alphaSlider.min = '0';
  alphaSlider.max = '100';
  alphaSlider.value = Math.round((entry.opacity ?? (entry.isSplat ? 1 : entry.mesh.material.opacity)) * 100);
  alphaSlider.title = 'Opacity';
  if (entry.isSplat) {
    // Opacity scales the splat alpha via the injected shader uniform.
    alphaSlider.addEventListener('input', () => {
      entry.opacity = parseInt(alphaSlider.value, 10) / 100;
      State.requestRender();
    });
  } else {
    alphaSlider.addEventListener('input', () => {
      const val = parseInt(alphaSlider.value, 10) / 100;
      entry.mesh.material.opacity = val;
      entry.opacity = val;
      if (entry.isPointCloud && entry.pointShape === 'round') applyPointCloudSettings(entry);
    });
  }

  const nameSpan = document.createElement('span');
  nameSpan.className = 'stl-name';
  nameSpan.textContent = entry.name;
  nameSpan.title = 'Click to select, double-click to rename';
  nameSpan.addEventListener('click', (e) => {
    e.stopPropagation();
    selectSTL(entry, item);
  });
  nameSpan.addEventListener('dblclick', () => {
    const input = document.createElement('input');
    input.type = 'text';
    input.className = 'val-input';
    input.style.width = '100px';
    input.value = entry.name;
    nameSpan.style.display = 'none';
    nameSpan.parentNode.insertBefore(input, nameSpan.nextSibling);
    input.focus();
    input.select();
    const finish = (apply) => {
      if (apply && input.value.trim()) {
        entry.name = input.value.trim();
        nameSpan.textContent = entry.name;
        entry.label.element.textContent = entry.name;
      }
      input.remove();
      nameSpan.style.display = '';
    };
    input.addEventListener('blur', () => finish(true));
    input.addEventListener('keydown', (e) => {
      if (e.key === 'Enter') { e.preventDefault(); finish(true); }
      if (e.key === 'Escape') finish(false);
    });
  });

  const visBtn = document.createElement('button');
  visBtn.className = 'stl-vis';
  visBtn.textContent = '\uD83D\uDC41';
  visBtn.title = 'Toggle visibility';
  // Held on the entry so anything that changes visibility behind the list's
  // back — a scene restore, the WebSocket API — can bring the eye back in
  // step via syncSTLVisibility().
  entry._visBtn = visBtn;
  visBtn.style.opacity = entry.mesh.visible ? 1 : 0.3;
  visBtn.addEventListener('click', () => {
    entry.mesh.visible = !entry.mesh.visible;
    visBtn.style.opacity = entry.mesh.visible ? 1 : 0.3;
    State.requestRender();
  });

  let splatToggleBtn = null;
  if (entry.isSplat && entry._collisionPoints) {
    splatToggleBtn = document.createElement('button');
    splatToggleBtn.className = 'stl-vis';
    splatToggleBtn.textContent = '\u2b22';
    splatToggleBtn.title = 'Toggle splat / point cloud';
    entry._splatToggleBtn = splatToggleBtn;
    splatToggleBtn.style.opacity = entry._splatViewer.visible ? 1 : 0.3;
    splatToggleBtn.addEventListener('click', () => {
      const splatOn = entry._splatViewer.visible;
      entry._splatViewer.visible = !splatOn;
      entry._collisionPoints.visible = splatOn;
      entry._collisionPoints.material.visible = splatOn;
      splatToggleBtn.style.opacity = entry._splatViewer.visible ? 1 : 0.3;
      State.requestRender();
    });
  }

  const rmBtn = document.createElement('button');
  rmBtn.className = 'stl-rm';
  rmBtn.textContent = '\u2715';
  rmBtn.title = 'Remove';
  rmBtn.addEventListener('click', () => removeSTLEntry(entry));

  const dupBtn = document.createElement('button');
  dupBtn.className = 'stl-vis';
  dupBtn.textContent = '\u2398';
  dupBtn.title = 'Duplicate';
  dupBtn.addEventListener('click', (e) => {
    e.stopPropagation();
    duplicateSTL(entry);
  });

  item.appendChild(colorSwatch);
  item.appendChild(alphaSlider);
  item.appendChild(nameSpan);
  item.appendChild(dupBtn);
  if (splatToggleBtn) item.appendChild(splatToggleBtn);
  item.appendChild(visBtn);
  item.appendChild(rmBtn);
  list.appendChild(item);
  entry._ui = { item, colorSwatch, alphaSlider, nameSpan };
}

// Bring a row back in line with its object after something other than the
// row changed it (an undo, say).
export function syncSTLListItem(entry) {
  const ui = entry._ui;
  if (ui) {
    ui.colorSwatch.value = '#' + new THREE.Color(entry.isSplat ? (entry._splatTint ?? 0xffffff) : entry.color).getHexString();
    ui.alphaSlider.value = Math.round((entry.opacity ?? 1) * 100);
    ui.nameSpan.textContent = entry.name;
  }
  if (entry.label) entry.label.element.textContent = entry.name;
  syncSTLVisibility(entry);
}

// Take an object out of the scene and the list, and free its GPU data.
export function removeSTLEntry(entry) {
  if (State.selectedSTL === entry) deselectSTL();
  entry.mesh.removeFromParent();
  if (entry.isSplat) {
    if (entry._splatViewer) entry._splatViewer.dispose();
    if (entry._blobUrl) URL.revokeObjectURL(entry._blobUrl);
    if (entry._collisionPoints) {
      entry._collisionPoints.geometry.dispose();
      entry._collisionPoints.material.dispose();
    }
  } else {
    entry.mesh.geometry?.dispose();
    entry.mesh.material?.dispose();
  }
  const si = State.importedSTLs.indexOf(entry);
  if (si >= 0) State.importedSTLs.splice(si, 1);
  entry._ui?.item.remove();
  if (entry.isSplat && !State.importedSTLs.some(s => s.isSplat)) {
    State.setContinuousRender('splat', false);
  }
  State.requestRender();
}

// ============================================================
// STL Selection & Transform
// ============================================================
// STL parent-link assignment (multi-device aware)
const _reparentMat = new THREE.Matrix4();

export function resolveParentLink(parentValue) {
  // parentValue is either 'devId:linkName' (new format) or just 'linkName' (legacy)
  if (!parentValue) return { dev: null, linkName: null };
  if (parentValue.includes(':')) {
    const [devId, linkName] = parentValue.split(':', 2);
    const dev = State.devices.find(d => d.id === devId);
    return { dev: dev || null, linkName };
  }
  // Legacy: search all devices for this link name
  for (const dev of State.devices) {
    if (dev.linkToJoint[parentValue] !== undefined) {
      return { dev, linkName: parentValue };
    }
  }
  return { dev: null, linkName: parentValue };
}

export function setSTLParent(entry, parentValue, preserveLocal = false) {
  const mesh = entry.mesh;
  const { dev, linkName } = resolveParentLink(parentValue);

  if (!preserveLocal) {
    mesh.updateWorldMatrix(true, false);
    _reparentMat.copy(mesh.matrixWorld);
  }

  mesh.removeFromParent();

  let targetGroup = null;
  if (dev && linkName) {
    if (dev.linkToJoint[linkName] !== undefined) {
      targetGroup = dev.jointRotGroups[dev.linkToJoint[linkName]];
    } else if (dev.parentGroups && dev.parentGroups[linkName]) {
      targetGroup = dev.parentGroups[linkName];
    }
  }

  if (targetGroup) {
    if (!preserveLocal) {
      targetGroup.updateWorldMatrix(true, false);
      const localMat = targetGroup.matrixWorld.clone().invert().multiply(_reparentMat);
      localMat.decompose(mesh.position, mesh.quaternion, mesh.scale);
      mesh.rotation.setFromQuaternion(mesh.quaternion);
    }
    targetGroup.add(mesh);
    entry.parentLink = dev.id + ':' + linkName;
  } else {
    if (!preserveLocal) {
      _reparentMat.decompose(mesh.position, mesh.quaternion, mesh.scale);
      mesh.rotation.setFromQuaternion(mesh.quaternion);
    }
    State.scene.add(mesh);
    entry.parentLink = null;
  }
}

export function selectSTL(entry, listItem) {
  deselectSTL();
  State.setSelectedSTL(entry);
  State.setSelectedListItem(listItem || null);

  State.stlTransformControls.attach(entry.mesh);
  document.getElementById('stl-mode').style.display = 'block';
  document.getElementById('stl-origin').style.display = canSetOrigin(entry) ? 'flex' : 'none';
  document.getElementById('stl-sel-name').textContent = entry.name;
  document.getElementById('stlParentSelect').value = entry.parentLink || '';
  refreshObjectLockSelect(entry);
  syncSTLNumericInputs(entry);

  const pointsRow = document.getElementById('stl-points');
  if (entry.isPointCloud) {
    pointsRow.style.display = 'block';
    document.getElementById('pointShapeSelect').value = entry.pointShape || 'square';
    const mm = (entry.pointSize ?? DEFAULT_POINT_SIZE) * 1000;
    document.getElementById('pointSizeSlider').value = mm;
    document.getElementById('pointSizeVal').textContent = mm.toFixed(1) + ' mm';
  } else {
    pointsRow.style.display = 'none';
  }

  if (listItem) listItem.classList.add('selected');
}

export function syncSTLNumericInputs(entry) {
  if (!entry) return;
  const m = entry.mesh;
  const fmt = v => +v.toFixed(2);
  const fmtScale = v => +v.toFixed(6);
  document.getElementById('stlPosX').value = fmt(m.position.x * 1000);
  document.getElementById('stlPosY').value = fmt(m.position.z * 1000);
  document.getElementById('stlPosZ').value = fmt(m.position.y * 1000);
  document.getElementById('stlRotX').value = fmt(m.rotation.x * (180 / Math.PI));
  document.getElementById('stlRotY').value = fmt(m.rotation.z * (180 / Math.PI));
  document.getElementById('stlRotZ').value = fmt(m.rotation.y * (180 / Math.PI));
  document.getElementById('stlScX').value = fmtScale(m.scale.x);
  document.getElementById('stlScY').value = fmtScale(m.scale.z);
  document.getElementById('stlScZ').value = fmtScale(m.scale.y);
}

export function deselectSTL() {
  if (State.selectedSTL) {
    setOriginEditMode(false);
    State.stlTransformControls.detach();
    State.stlTransformControls.setSpace('world');
    if (State.selectedListItem) State.selectedListItem.classList.remove('selected');
    State.setSelectedSTL(null);
    State.setSelectedListItem(null);
    document.getElementById('stl-mode').style.display = 'none';
    document.getElementById('stl-sel-name').textContent = '';
    document.getElementById('stlSpaceBtn').textContent = 'World';
    document.getElementById('stlSpaceBtn').classList.remove('active');
  }
}

export function setSTLTransformMode(mode) {
  if (mode !== 'translate' && _originEditEntry) setOriginEditMode(false);
  State.stlTransformControls.setMode(mode);
  document.getElementById('stlModeT').classList.toggle('active', mode === 'translate');
  document.getElementById('stlModeR').classList.toggle('active', mode === 'rotate');
  document.getElementById('stlModeS').classList.toggle('active', mode === 'scale');
}
