// Storage status and providers live in memory. Keep credentials on the server.
export const el = id => document.getElementById(id);

export function openStorageDialog(dialog) {
  if (!dialog) return;
  if (typeof window !== 'undefined' && typeof window.hcOpenDialog === 'function') {
    window.hcOpenDialog(dialog);
    return;
  }
  dialog.classList?.add?.('hc-modal-dialog');
  dialog.setAttribute?.('aria-modal', 'true');
  if (typeof dialog.show === 'function') {
    try { if (!dialog.open) dialog.show(); } catch (_) {}
  }
  if (!dialog.open) {
    dialog.setAttribute?.('open', '');
    try { dialog.open = true; } catch (_) {}
  }
}

export function closeStorageDialog(dialog) {
  if (!dialog) return;
  if (typeof window !== 'undefined' && typeof window.hcCloseDialog === 'function') {
    window.hcCloseDialog(dialog);
    return;
  }
  dialog.classList?.remove?.('hc-modal-dialog');
  try {
    if (typeof dialog.close === 'function') {
      if (dialog.open) dialog.close();
    } else {
      dialog.open = false;
      dialog.removeAttribute?.('open');
    }
  } catch (_) {
    try { dialog.open = false; } catch (_) {}
    try { dialog.removeAttribute?.('open'); } catch (_) {}
  }
}

export const CATEGORY_LABELS = {
  all: '全部',
  object_storage: '对象存储',
  cloud_drive: '常见网盘',
  protocol: '标准协议 / NAS',
  dataset_hub: '数据集社区',
};

export let providers = [];
export let state = {
  settings: { enabled: false, auto_upload: false, default_target_id: null, default_upload_mode: 'preserve_tree', max_concurrency: 2 },
  targets: [],
  jobs: [],
  counts: {},
};

export let selectedProviderId = 's3';

export function formatBytes(bytes) {
  const n = Number(bytes) || 0;
  if (n < 1024) return `${n} B`;
  if (n < 1024 * 1024) return `${(n / 1024).toFixed(1)} KB`;
  if (n < 1024 * 1024 * 1024) return `${(n / (1024 * 1024)).toFixed(2)} MB`;
  return `${(n / (1024 * 1024 * 1024)).toFixed(2)} GB`;
}

export function formatSpeed(bps) {
  const n = Number(bps) || 0;
  if (n <= 0) return '';
  return `${formatBytes(n)}/s`;
}

export function notifyToast(text, isError = false) {
  if (typeof window.toast === 'function') window.toast(text, isError);
}

export function setBanner(text, kind = '') {
  const node = el('storageBanner');
  if (!node) return;
  node.textContent = text || '';
  node.className = 'storage-banner' + (kind ? ' ' + kind : '');
}

async function apiCall(path, options = {}) {
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), 30000);
  try {
    const hasBody = options.body !== undefined;
    const resp = await fetch('/api/storage/' + path, {
      cache: 'no-store',
      signal: controller.signal,
      ...options,
      headers: {
        ...(hasBody ? { 'Content-Type': 'application/json' } : {}),
        ...(options.headers || {}),
      },
    });
    const data = await resp.json().catch(() => ({}));
    if (!resp.ok) {
      const msg = data.error || data.reason || `请求失败（HTTP ${resp.status}）`;
      const err = new Error(msg);
      err.code = data.code || '';
      throw err;
    }
    return data;
  } catch (err) {
    if (err.name === 'AbortError') throw new Error('请求超时，请检查网络连接后重试');
    throw err;
  } finally {
    clearTimeout(timer);
  }
}

export const get = path => apiCall(path);
export const post = (path, body) => apiCall(path, { method: 'POST', body: JSON.stringify(body ?? {}) });
export const put = (path, body) => apiCall(path, { method: 'PUT', body: JSON.stringify(body ?? {}) });
export const del = path => apiCall(path, { method: 'DELETE' });

export function findProvider(id) {
  return providers.find(p => p.id === id) || null;
}

export function findTarget(id) {
  return (state.targets || []).find(t => t.id === id) || null;
}

// Refreshes and settings changes always replace the entire server snapshot.
let renderStatus;
export function bindStorageView(render) {
  renderStatus = render;
}

export function selectProvider(id) {
  selectedProviderId = id;
}

export async function saveSettings(changes) {
  state = await post('settings', changes);
  renderStatus();
}

export async function loadProviders() {
  try {
    const provRes = await get('providers');
    providers = provRes.providers || [];
  } catch (err) {
    setBanner(`读取存储驱动列表失败：${err.message}`, 'error');
  }
}

export async function refreshStatus() {
  try {
    state = await get('status');
    renderStatus();
  } catch (err) {
    setBanner(`读取上传状态失败：${err.message}`, 'error');
  }
}
