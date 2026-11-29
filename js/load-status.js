// ============================================================
// js/load-status.js — on-screen progress for slow imports
//
// Point clouds and Gaussian splats can run to hundreds of MB. Reading the
// file, parsing it and (for splats) building the sort buffers each take
// seconds, and the PLY parse blocks the main thread outright, so without
// feedback the viewer looks hung. Each load gets a small card in a stack at
// the bottom of the viewport showing its name, the current stage and, where
// known, a progress bar.
// ============================================================

let _stack = null;

function _getStack() {
  if (_stack) return _stack;
  if (typeof document === 'undefined' || !document.body || !document.createElement) return null;
  _stack = document.createElement('div');
  _stack.id = 'load-status';
  _stack.setAttribute('role', 'status');
  _stack.setAttribute('aria-live', 'polite');
  document.body.appendChild(_stack);
  return _stack;
}

function _formatBytes(n) {
  if (!(n > 0)) return '';
  if (n < 1024 * 1024) return `${(n / 1024).toFixed(0)} KB`;
  if (n < 1024 * 1024 * 1024) return `${(n / (1024 * 1024)).toFixed(1)} MB`;
  return `${(n / (1024 * 1024 * 1024)).toFixed(2)} GB`;
}

const _noop = { update() {}, done() {}, fail() {} };

// Start a progress card. `size` (bytes) is shown beside the name when given.
// Returns { update(stage, fraction?), done(), fail(message) }; fraction is
// 0..1, or omitted/null for an indeterminate (animated) bar.
export function beginLoad(name, size = 0) {
  const stack = _getStack();
  if (!stack) return _noop;

  const card = document.createElement('div');
  card.className = 'load-card';
  const title = document.createElement('div');
  title.className = 'load-title';
  const spinner = document.createElement('span');
  spinner.className = 'load-spinner';
  const nameEl = document.createElement('span');
  nameEl.className = 'load-name';
  nameEl.textContent = name;
  nameEl.title = name;
  const sizeEl = document.createElement('span');
  sizeEl.className = 'load-size';
  sizeEl.textContent = _formatBytes(size);
  title.append(spinner, nameEl, sizeEl);
  const stageEl = document.createElement('div');
  stageEl.className = 'load-stage';
  const bar = document.createElement('div');
  bar.className = 'load-bar indeterminate';
  const fill = document.createElement('div');
  fill.className = 'load-fill';
  bar.appendChild(fill);
  card.append(title, stageEl, bar);
  stack.appendChild(card);

  const startedAt = performance.now();
  let finished = false;

  const remove = (delay) => setTimeout(() => {
    card.classList.add('leaving');
    setTimeout(() => card.remove(), 300);
  }, delay);

  return {
    update(stage, fraction = null) {
      if (finished) return;
      stageEl.textContent = stage;
      if (fraction == null || !isFinite(fraction)) {
        bar.classList.add('indeterminate');
        fill.style.width = '';
      } else {
        bar.classList.remove('indeterminate');
        fill.style.width = `${Math.round(Math.min(1, Math.max(0, fraction)) * 100)}%`;
      }
    },
    done(stage = 'Loaded') {
      if (finished) return;
      finished = true;
      const secs = (performance.now() - startedAt) / 1000;
      stageEl.textContent = secs >= 1 ? `${stage} in ${secs.toFixed(1)} s` : stage;
      bar.classList.remove('indeterminate');
      fill.style.width = '100%';
      card.classList.add('ok');
      remove(1500);
    },
    fail(message = 'Failed to load') {
      if (finished) return;
      finished = true;
      stageEl.textContent = message;
      bar.classList.remove('indeterminate');
      card.classList.add('error');
      card.title = 'Click to dismiss';
      card.style.cursor = 'pointer';
      card.addEventListener('click', () => remove(0), { once: true });
      remove(8000);
    },
  };
}

// Resolve after the browser has painted, so a status change made just before
// a long synchronous step (PLY parse, point extraction) is actually visible.
export function nextPaint() {
  if (typeof requestAnimationFrame !== 'function') return Promise.resolve();
  return new Promise(r => requestAnimationFrame(() => setTimeout(r, 0)));
}

// Read a File into an ArrayBuffer, reporting read progress to a status card.
export function readFileWithProgress(file, status) {
  return new Promise((resolve, reject) => {
    const reader = new FileReader();
    reader.onprogress = (e) => {
      if (e.lengthComputable) status.update('Reading file…', e.loaded / e.total);
    };
    reader.onload = () => resolve(reader.result);
    reader.onerror = () => reject(reader.error || new Error('File read failed'));
    status.update('Reading file…', 0);
    reader.readAsArrayBuffer(file);
  });
}
