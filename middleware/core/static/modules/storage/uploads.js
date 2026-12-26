import {
  closeStorageDialog,
  el,
  findTarget,
  formatBytes,
  get,
  notifyToast,
  openStorageDialog,
  post,
  refreshStatus,
  setBanner,
  state,
} from './model.js';
import { openTargetDialog } from './target_editor.js';

// Remote browser state
let browseTargetId = null;
let browsePath = '/';
let browseOnPick = null;

// Upload dialog state
let uploadPreselected = []; // [{ id, name, format }]

// ── Remote Directory Browser Dialog ────────────────────────────────────────

async function loadBrowseDir(path) {
  browsePath = path || '/';
  const crumbs = el('storageBrowseCrumbs');
  const listEl = el('storageBrowseList');
  const msgEl = el('storageBrowseMsg');
  if (msgEl) msgEl.textContent = '正在加载远端目录…';
  if (crumbs) {
    crumbs.replaceChildren();
    const rootBtn = document.createElement('button');
    rootBtn.type = 'button';
    rootBtn.textContent = '/';
    rootBtn.onclick = () => void loadBrowseDir('/');
    crumbs.append(rootBtn);
    const segs = browsePath.split('/').filter(Boolean);
    let acc = '';
    for (const seg of segs) {
      acc += '/' + seg;
      const sep = document.createElement('span');
      sep.textContent = '›';
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.textContent = seg;
      const targetAcc = acc;
      btn.onclick = () => void loadBrowseDir(targetAcc);
      crumbs.append(sep, btn);
    }
  }
  try {
    const res = await get(
      `targets/${encodeURIComponent(browseTargetId)}/browse?path=${encodeURIComponent(browsePath)}`
    );
    browsePath = res.path || browsePath;
    listEl.replaceChildren();
    const entries = res.entries || [];
    if (!entries.length) {
      const empty = document.createElement('div');
      empty.className = 'storage-dir-row';
      empty.style.color = 'var(--muted)';
      empty.textContent = '当前目录为空';
      listEl.append(empty);
    } else {
      for (const entry of entries) {
        const row = document.createElement('div');
        row.className = 'storage-dir-row' + (entry.is_dir ? ' is-dir' : '');
        const left = document.createElement('span');
        left.textContent = (entry.is_dir ? '📁 ' : '📄 ') + entry.name;
        const right = document.createElement('span');
        right.style.fontSize = '12px';
        right.style.color = 'var(--muted)';
        right.textContent = entry.is_dir ? '进入' : formatBytes(entry.size);
        row.append(left, right);
        if (entry.is_dir) {
          row.onclick = () => void loadBrowseDir(entry.path);
        }
        listEl.append(row);
      }
    }
    if (msgEl) msgEl.textContent = `当前路径：${browsePath}`;
  } catch (err) {
    if (msgEl) msgEl.textContent = `加载目录失败：${err.message}`;
  }
}

export function openBrowseDialog(targetId, initialPath, onPick) {
  browseTargetId = targetId;
  browseOnPick = onPick;
  el('storageBrowseNewFolder').value = '';
  openStorageDialog(el('storageBrowseDialog'));
  void loadBrowseDir(initialPath || '/');
}

// ── Upload Datasets Dialog (shared by #uploads & #datasets) ────────────────

export async function openUploadDialog(preselected = []) {
  if (state.settings?.enabled !== true) {
    setBanner('上传总开关已关闭，请先开启上传功能', 'error');
    notifyToast('上传总开关已关闭，请先在「上传管理」页开启上传功能', true);
    return;
  }
  if (!(state.targets || []).length) {
    notifyToast('请先在「上传管理」页添加一个网盘或对象存储目标', true);
    openTargetDialog();
    return;
  }
  uploadPreselected = preselected || [];
  const targetSel = el('storageUploadTarget');
  targetSel.replaceChildren(
    ...(state.targets || []).map(t => new Option(`${t.name}（${t.provider_name}）`, t.id))
  );
  targetSel.value = state.settings?.default_target_id || state.targets[0].id;
  const chosenTarget = findTarget(targetSel.value);
  el('storageUploadRemoteDir').value = chosenTarget?.config?.base_path || '/';
  el('storageUploadModeSelect').value = state.settings?.default_upload_mode || 'preserve_tree';
  el('storageUploadError').textContent = '';

  const summary = el('storageUploadSelectedSummary');
  const pickerWrap = el('storageUploadDatasetPickerWrap');
  const picker = el('storageUploadDatasetPicker');
  if (uploadPreselected.length > 0) {
    summary.hidden = false;
    pickerWrap.hidden = true;
    summary.textContent = uploadPreselected.length === 1
      ? `待上传数据集：${uploadPreselected[0].name}（${uploadPreselected[0].format || 'MCAP'}）`
      : `已选择 ${uploadPreselected.length} 个数据集：${uploadPreselected.map(i => i.name).join('、')}`;
  } else {
    summary.hidden = true;
    pickerWrap.hidden = false;
    picker.textContent = '正在读取本地数据集列表…';
    try {
      const resp = await fetch('/api/recordings?format=all&compact=1', { cache: 'no-store' });
      const data = await resp.json();
      const files = (data.files || []).filter(f => !f.is_current && f.export_state !== 'exporting' && f.export_state !== 'error');
      picker.replaceChildren();
      if (!files.length) {
        picker.textContent = '暂无可上传的本地数据集。';
      } else {
        for (const f of files) {
          const label = document.createElement('label');
          label.className = 'storage-dataset-option';
          const cb = document.createElement('input');
          cb.type = 'checkbox';
          cb.value = f.id || f.filename;
          const text = document.createElement('span');
          text.textContent = `${f.filename} (${f.format || 'MCAP'}, ${f.size_human || formatBytes(f.size_bytes)})`;
          label.append(cb, text);
          picker.append(label);
        }
      }
    } catch (err) {
      picker.textContent = `加载本地数据集失败：${err.message}`;
    }
  }
  openStorageDialog(el('storageUploadDialog'));
}

export function bindUploadDialogs() {
  // Browse dialog events
  el('storageBrowseClose').onclick = () => closeStorageDialog(el('storageBrowseDialog'));
  el('storageBrowsePickBtn').onclick = () => {
    const picked = browsePath || '/';
    closeStorageDialog(el('storageBrowseDialog'));
    if (typeof browseOnPick === 'function') browseOnPick(picked);
  };
  el('storageBrowseMkdirBtn').onclick = async () => {
    const folder = el('storageBrowseNewFolder').value.trim();
    if (!folder) return;
    const full = (browsePath === '/' ? '' : browsePath) + '/' + folder;
    try {
      await post(`targets/${encodeURIComponent(browseTargetId)}/mkdir`, { path: full });
      el('storageBrowseNewFolder').value = '';
      await loadBrowseDir(full);
    } catch (err) {
      el('storageBrowseMsg').textContent = `新建文件夹失败：${err.message}`;
    }
  };

  // Upload dialog events
  el('storageUploadTarget').onchange = () => {
    const chosen = findTarget(el('storageUploadTarget').value);
    if (chosen) el('storageUploadRemoteDir').value = chosen.config?.base_path || '/';
  };
  el('storageUploadBrowseBtn').onclick = () => {
    const tid = el('storageUploadTarget').value;
    if (!tid) return;
    openBrowseDialog(tid, el('storageUploadRemoteDir').value || '/', picked => {
      el('storageUploadRemoteDir').value = picked;
    });
  };
  el('storageUploadCancel').onclick = () => el('storageUploadDialog').close();
  el('storageUploadForm').onsubmit = async event => {
    event.preventDefault();
    const errEl = el('storageUploadError');
    errEl.textContent = '';
    const ids = uploadPreselected.length > 0
      ? uploadPreselected.map(item => item.id)
      : [...el('storageUploadDatasetPicker').querySelectorAll('input[type=checkbox]:checked')].map(cb => cb.value);
    if (!ids.length) {
      errEl.textContent = '请至少选择一个数据集';
      return;
    }
    const btn = el('storageUploadSubmit');
    btn.disabled = true;
    btn.textContent = '正在加入队列…';
    try {
      const res = await post('jobs', {
        datasets: ids,
        target_id: el('storageUploadTarget').value,
        remote_dir: el('storageUploadRemoteDir').value.trim() || '/',
        upload_mode: el('storageUploadModeSelect').value,
      });
      if (res.failed?.length) {
        errEl.textContent = `已入队 ${res.jobs?.length || 0} 个，失败 ${res.failed.length} 个：`
          + res.failed.map(f => `${f.dataset_id}: ${f.error}`).join('；');
      } else {
        el('storageUploadDialog').close();
        notifyToast(`已加入上传队列 ${res.jobs?.length || ids.length} 个数据集`);
        setBanner(`已提交 ${res.jobs?.length || ids.length} 个上传任务`, 'ok');
      }
      await refreshStatus();
    } catch (err) {
      errEl.textContent = err.message;
    } finally {
      btn.disabled = false;
      btn.textContent = '开始上传';
    }
  };
}
