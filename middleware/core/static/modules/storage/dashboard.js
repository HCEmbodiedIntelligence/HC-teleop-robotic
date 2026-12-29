import {
  CATEGORY_LABELS,
  del,
  el,
  formatBytes,
  formatSpeed,
  post,
  put,
  refreshStatus,
  saveSettings,
  setBanner,
  state,
} from './model.js';
import { openTargetDialog } from './target_editor.js';
import { openOAuthDialog } from './oauth.js';
import { openBrowseDialog, openUploadDialog } from './uploads.js';

const CATEGORY_ORDER = ['object_storage', 'cloud_drive', 'protocol', 'dataset_hub'];

const JOB_STATE_META = {
  queued: { label: '等待上传', cls: 'warn' },
  uploading: { label: '上传中', cls: 'primary' },
  paused: { label: '已暂停', cls: 'warn' },
  completed: { label: '已完成', cls: 'ok' },
  failed: { label: '失败', cls: 'err' },
  cancelled: { label: '已取消', cls: '' },
};

let activeCategory = 'all';

// ── Render Global Settings ─────────────────────────────────────────────────

function renderSettings() {
  const settings = state.settings || {};
  const targets = state.targets || [];
  const enabledEl = el('storageEnabled');
  const autoEl = el('storageAutoUpload');
  const defaultWrap = el('storageDefaultTargetWrap');
  const defaultSel = el('storageDefaultTarget');
  const modeSel = el('storageUploadMode');
  if (enabledEl) enabledEl.checked = settings.enabled === true;
  if (autoEl) {
    autoEl.checked = Boolean(settings.auto_upload);
    autoEl.disabled = settings.enabled !== true;
  }
  if (defaultWrap) {
    defaultWrap.hidden = targets.length === 0;
  }
  if (defaultSel) {
    const options = [new Option('未设置默认目标', '')];
    for (const t of targets) {
      options.push(new Option(`${t.name}（${t.provider_name}）`, t.id));
    }
    defaultSel.replaceChildren(...options);
    defaultSel.value = settings.default_target_id || '';
    defaultSel.disabled = targets.length === 0;
  }
  if (modeSel) {
    modeSel.value = settings.default_upload_mode || 'preserve_tree';
  }
}

// ── Render Storage Target Cards ────────────────────────────────────────────

function presentCategories() {
  const targets = state.targets || [];
  const counts = new Map();
  for (const t of targets) {
    if (!t.category) continue;
    counts.set(t.category, (counts.get(t.category) || 0) + 1);
  }
  const ordered = [];
  for (const key of CATEGORY_ORDER) {
    if (counts.has(key)) ordered.push([key, counts.get(key)]);
  }
  for (const [key, count] of counts.entries()) {
    if (!CATEGORY_ORDER.includes(key)) ordered.push([key, count]);
  }
  return ordered;
}

function renderCategoryTabs() {
  const row = el('storageFilterRow');
  const wrap = el('storageCategoryTabs');
  if (!wrap) return;
  wrap.replaceChildren();

  const targets = state.targets || [];
  const present = presentCategories();
  if (!targets.length || !present.length) {
    activeCategory = 'all';
    if (row) row.hidden = true;
    return;
  }
  if (row) row.hidden = false;

  const tabs = [];
  if (present.length === 1) {
    activeCategory = present[0][0];
    tabs.push([present[0][0], CATEGORY_LABELS[present[0][0]] || present[0][0], present[0][1]]);
  } else {
    if (activeCategory !== 'all' && !present.some(([k]) => k === activeCategory)) {
      activeCategory = 'all';
    }
    tabs.push(['all', CATEGORY_LABELS.all, targets.length]);
    for (const [key, count] of present) {
      tabs.push([key, CATEGORY_LABELS[key] || key, count]);
    }
  }

  for (const [key, label, count] of tabs) {
    const btn = document.createElement('button');
    btn.type = 'button';
    btn.className = 'storage-tab' + (activeCategory === key ? ' active' : '');
    btn.dataset.category = key;
    btn.textContent = `${label} (${count})`;
    btn.onclick = () => {
      activeCategory = key;
      renderCategoryTabs();
      renderTargets();
    };
    wrap.append(btn);
  }
}

function targetStatusBadge(target) {
  const check = target.last_check;
  if (target.auth_mode === 'oauth2' && !target.oauth_connected) {
    return { text: '待登录授权', cls: 'warn' };
  }
  if (check?.ok) return { text: '已连接', cls: 'ok' };
  if (check && check.ok === false) return { text: '连接异常', cls: 'err' };
  if (target.auth_mode === 'oauth2' && target.oauth_connected) {
    return { text: '已授权', cls: 'ok' };
  }
  return { text: '未验证', cls: '' };
}

function renderTargets() {
  const grid = el('storageTargetGrid');
  if (!grid) return;
  grid.replaceChildren();

  const list = (state.targets || []).filter(
    t => activeCategory === 'all' || t.category === activeCategory
  );

  if (!list.length) {
    const empty = document.createElement('div');
    empty.className = 'storage-empty-card';
    const title = document.createElement('h3');
    title.textContent = (state.targets || []).length
      ? '当前分类下暂无存储目标'
      : '尚未配置存储目标';
    const desc = document.createElement('p');
    desc.textContent = '点击右上角「+ 添加存储目标」配置常见网盘、对象存储、WebDAV、SFTP 或 Hugging Face Hub，支持多账号并存。';
    empty.append(title, desc);
    grid.append(empty);
    return;
  }

  for (const target of list) {
    const card = document.createElement('article');
    card.className = 'storage-target-card' + (target.is_default ? ' is-default' : '');

    const head = document.createElement('div');
    head.className = 'storage-card-head';
    const titleWrap = document.createElement('div');
    titleWrap.className = 'storage-card-title';
    const nameSpan = document.createElement('span');
    nameSpan.textContent = target.name;
    titleWrap.append(nameSpan);

    const provBadge = document.createElement('span');
    provBadge.className = 'storage-badge';
    provBadge.textContent = target.provider_name;
    titleWrap.append(provBadge);

    if (target.is_default) {
      const defBadge = document.createElement('span');
      defBadge.className = 'storage-badge primary';
      defBadge.textContent = '默认目标';
      titleWrap.append(defBadge);
    }

    const st = targetStatusBadge(target);
    const statusBadge = document.createElement('span');
    statusBadge.className = 'storage-badge' + (st.cls ? ' ' + st.cls : '');
    statusBadge.textContent = st.text;
    head.append(titleWrap, statusBadge);

    const meta = document.createElement('div');
    meta.className = 'storage-card-meta';
    const summaryLine = document.createElement('div');
    const cfg = target.config || {};
    const detailText = target.last_check?.account
      || (cfg.bucket ? `Bucket: ${cfg.bucket} · ${cfg.endpoint || ''}` : '')
      || (cfg.repo_id ? `Repo: datasets/${cfg.repo_id}` : '')
      || (cfg.host ? `${cfg.username || ''}@${cfg.host}:${cfg.port || 22}` : '')
      || cfg.endpoint
      || '等待配置';
    summaryLine.textContent = detailText;
    meta.append(summaryLine);

    const dirLine = document.createElement('div');
    dirLine.textContent = '默认目录：';
    const code = document.createElement('code');
    code.textContent = cfg.base_path || '/';
    dirLine.append(code);
    meta.append(dirLine);

    if (target.last_check && target.last_check.message) {
      const msgLine = document.createElement('div');
      msgLine.textContent = target.last_check.message;
      if (target.last_check.ok === false) msgLine.style.color = 'var(--red)';
      meta.append(msgLine);
    }

    card.append(head, meta);

    const used = target.last_check?.quota_used;
    const total = target.last_check?.quota_total;
    if (typeof used === 'number' && typeof total === 'number' && total > 0) {
      const pct = Math.min(100, Math.max(0, Math.round((used * 100) / total)));
      const quota = document.createElement('div');
      quota.className = 'storage-quota';
      const qText = document.createElement('div');
      qText.textContent = `空间使用：${formatBytes(used)} / ${formatBytes(total)} (${pct}%)`;
      const bar = document.createElement('div');
      bar.className = 'storage-bar';
      const fill = document.createElement('span');
      fill.style.width = `${pct}%`;
      bar.append(fill);
      quota.append(qText, bar);
      card.append(quota);
    }

    const actions = document.createElement('div');
    actions.className = 'storage-card-actions';

    if (target.auth_mode === 'oauth2') {
      const oauthBtn = document.createElement('button');
      oauthBtn.type = 'button';
      oauthBtn.className = target.oauth_connected ? '' : 'primary';
      oauthBtn.textContent = target.oauth_connected ? '重新授权' : '登录授权';
      oauthBtn.onclick = () => openOAuthDialog(target);
      actions.append(oauthBtn);
    }

    if (!target.is_default) {
      const defBtn = document.createElement('button');
      defBtn.type = 'button';
      defBtn.textContent = '设为默认';
      defBtn.onclick = async () => {
        try {
          await saveSettings({ default_target_id: target.id });
          setBanner(`已将「${target.name}」设为默认上传目标`, 'ok');
        } catch (err) {
          setBanner(err.message, 'error');
        }
      };
      actions.append(defBtn);
    }

    const testBtn = document.createElement('button');
    testBtn.type = 'button';
    testBtn.textContent = '测试连接';
    testBtn.onclick = async () => {
      testBtn.disabled = true;
      testBtn.textContent = '测试中…';
      try {
        const res = await post(`targets/${encodeURIComponent(target.id)}/test`);
        setBanner(`「${target.name}」${res.message || '连接成功'}`, 'ok');
        await refreshStatus();
      } catch (err) {
        setBanner(`「${target.name}」连接失败：${err.message}`, 'error');
        await refreshStatus();
      } finally {
        testBtn.disabled = false;
        testBtn.textContent = '测试连接';
      }
    };
    actions.append(testBtn);

    if (target.capabilities?.browse_dirs) {
      const browseBtn = document.createElement('button');
      browseBtn.type = 'button';
      browseBtn.textContent = '浏览目录';
      browseBtn.onclick = () => openBrowseDialog(target.id, target.config?.base_path || '/', async picked => {
        try {
          await put(`targets/${encodeURIComponent(target.id)}`, {
            name: target.name,
            config: { ...target.config, base_path: picked },
          });
          setBanner(`已更新「${target.name}」默认目录为 ${picked}`, 'ok');
          await refreshStatus();
        } catch (err) {
          setBanner(err.message, 'error');
        }
      });
      actions.append(browseBtn);
    }

    const editBtn = document.createElement('button');
    editBtn.type = 'button';
    editBtn.textContent = '编辑';
    editBtn.onclick = () => openTargetDialog(target);
    actions.append(editBtn);

    const delBtn = document.createElement('button');
    delBtn.type = 'button';
    delBtn.className = 'danger';
    delBtn.textContent = '删除';
    delBtn.onclick = async () => {
      const confirmMsg = `确认删除存储目标「${target.name}」及其保存的凭据？`;
      const confirmDialog = (typeof window !== 'undefined' && typeof window.hcConfirmDialog === 'function')
        ? window.hcConfirmDialog
        : (typeof globalThis !== 'undefined' && typeof globalThis.hcConfirmDialog === 'function'
          ? globalThis.hcConfirmDialog
          : null);
      const confirmed = confirmDialog
        ? await confirmDialog(confirmMsg, { title: '确认删除存储目标', confirmLabel: '确认删除', danger: true })
        : Boolean(typeof window !== 'undefined' && typeof window.confirm === 'function' ? window.confirm(confirmMsg) : false);
      if (!confirmed) return;
      try {
        await del(`targets/${encodeURIComponent(target.id)}`);
        setBanner(`已删除存储目标「${target.name}」`, 'ok');
        await refreshStatus();
      } catch (err) {
        setBanner(err.message, 'error');
      }
    };
    actions.append(delBtn);

    card.append(actions);
    grid.append(card);
  }
}

// ── Render Upload Job Queue ────────────────────────────────────────────────

function renderJobs() {
  const countsWrap = el('storageJobCounts');
  const counts = state.counts || {};
  if (countsWrap) {
    countsWrap.replaceChildren();
    for (const [label, val, cls] of [
      ['上传中', counts.uploading || 0, 'primary'],
      ['等待中', counts.queued || 0, 'warn'],
      ['已完成', counts.completed || 0, 'ok'],
      ['失败', counts.failed || 0, 'err'],
    ]) {
      const badge = document.createElement('span');
      badge.className = 'storage-badge' + (val > 0 && cls ? ' ' + cls : '');
      badge.textContent = `${label} ${val}`;
      countsWrap.append(badge);
    }
  }

  const tbody = el('storageJobRows');
  if (!tbody) return;
  tbody.replaceChildren();
  const jobs = state.jobs || [];
  if (!jobs.length) {
    const tr = document.createElement('tr');
    const td = document.createElement('td');
    td.colSpan = 6;
    td.textContent = '暂无上传任务。可在上方点击「选择本地数据集上传」，或在「数据集管理」页勾选数据集上传。';
    tr.append(td);
    tbody.append(tr);
    return;
  }

  for (const job of jobs) {
    const tr = document.createElement('tr');

    // Col 1: Dataset & format
    const tdDs = document.createElement('td');
    const dsTitle = document.createElement('strong');
    dsTitle.textContent = job.dataset_name || job.dataset_id;
    const dsFmt = document.createElement('div');
    dsFmt.style.fontSize = '11px';
    dsFmt.style.color = 'var(--muted)';
    dsFmt.textContent = `${job.dataset_format || 'MCAP'} · ${job.upload_mode === 'zip_archive' ? 'ZIP 打包' : '保留目录'}`;
    tdDs.append(dsTitle, dsFmt);

    // Col 2: Target & remote path
    const tdTarget = document.createElement('td');
    const tName = document.createElement('div');
    tName.textContent = job.target_name || job.target_id;
    const tPath = document.createElement('div');
    tPath.style.fontSize = '11px';
    tPath.style.color = 'var(--muted)';
    tPath.style.fontFamily = 'ui-monospace, Consolas, monospace';
    tPath.textContent = job.remote_path || job.remote_dir || '/';
    tdTarget.append(tName, tPath);

    // Col 3: State badge
    const tdState = document.createElement('td');
    const meta = JOB_STATE_META[job.state] || { label: job.state, cls: '' };
    const stBadge = document.createElement('span');
    stBadge.className = 'storage-badge' + (meta.cls ? ' ' + meta.cls : '');
    stBadge.textContent = meta.label;
    tdState.append(stBadge);

    // Col 4: Progress & speed
    const tdProg = document.createElement('td');
    tdProg.className = 'storage-progress-cell';
    const bar = document.createElement('div');
    bar.className = 'storage-bar' + (job.state === 'completed' ? ' ok' : job.state === 'failed' ? ' err' : '');
    const fill = document.createElement('span');
    fill.style.width = `${job.percent || 0}%`;
    bar.append(fill);
    const pMeta = document.createElement('div');
    pMeta.className = 'storage-progress-meta';
    const leftSpan = document.createElement('span');
    leftSpan.textContent = `${job.percent || 0}% · ${formatBytes(job.uploaded_bytes)} / ${formatBytes(job.total_bytes)}`;
    const rightSpan = document.createElement('span');
    rightSpan.textContent = job.state === 'uploading' && job.speed_bps > 0
      ? formatSpeed(job.speed_bps)
      : `${job.completed_files || 0}/${job.total_files || 0} 文件`;
    pMeta.append(leftSpan, rightSpan);
    tdProg.append(bar, pMeta);
    if (job.state === 'uploading' && job.current_file) {
      const cur = document.createElement('div');
      cur.style.fontSize = '11px';
      cur.style.color = 'var(--muted)';
      cur.textContent = `当前：${job.current_file}`;
      tdProg.append(cur);
    }

    // Col 5: Notes / Error
    const tdNote = document.createElement('td');
    tdNote.style.fontSize = '12px';
    tdNote.style.color = job.error ? 'var(--red)' : 'var(--muted)';
    tdNote.textContent = job.error || (job.state === 'completed' ? '上传完成' : '');

    // Col 6: Actions
    const tdAct = document.createElement('td');
    const actWrap = document.createElement('div');
    actWrap.style.display = 'flex';
    actWrap.style.gap = '6px';
    actWrap.style.flexWrap = 'wrap';

    const addAct = (label, fn, cls = '') => {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = ('btn-sm ' + cls).trim();
      btn.textContent = label;
      btn.onclick = async () => {
        btn.disabled = true;
        try {
          await fn();
          await refreshStatus();
        } catch (err) {
          setBanner(err.message, 'error');
        } finally {
          btn.disabled = false;
        }
      };
      actWrap.append(btn);
    };

    if (job.state === 'uploading' || job.state === 'queued') {
      addAct('暂停', () => post(`jobs/${encodeURIComponent(job.id)}/pause`));
      addAct('取消', () => post(`jobs/${encodeURIComponent(job.id)}/cancel`), 'danger');
    } else if (job.state === 'paused') {
      addAct('继续', () => post(`jobs/${encodeURIComponent(job.id)}/resume`), 'primary');
      addAct('取消', () => post(`jobs/${encodeURIComponent(job.id)}/cancel`), 'danger');
    } else if (job.state === 'failed' || job.state === 'cancelled') {
      addAct('重试', () => post(`jobs/${encodeURIComponent(job.id)}/retry`), 'primary');
      addAct('删除', () => del(`jobs/${encodeURIComponent(job.id)}`));
    } else if (job.state === 'completed') {
      addAct('删除记录', () => del(`jobs/${encodeURIComponent(job.id)}`));
    }

    tdAct.append(actWrap);
    tr.append(tdDs, tdTarget, tdState, tdProg, tdNote, tdAct);
    tbody.append(tr);
  }
}

export function renderAll() {
  renderSettings();
  renderCategoryTabs();
  renderTargets();
  renderJobs();
}

export function bindDashboard() {
  el('storageAddTargetBtn').onclick = () => openTargetDialog();
  el('storageOpenUploadBtn').onclick = () => void openUploadDialog([]);
  el('storageRefreshJobsBtn').onclick = () => void refreshStatus();
  el('storageClearJobsBtn').onclick = async () => {
    try {
      const res = await post('jobs/clear');
      setBanner(`已清理 ${res.removed || 0} 条已结束记录`, 'ok');
      await refreshStatus();
    } catch (err) {
      setBanner(err.message, 'error');
    }
  };

  el('storageEnabled').onchange = async () => {
    try {
      await saveSettings({ enabled: el('storageEnabled').checked });
      setBanner(el('storageEnabled').checked ? '通用上传功能已开启' : '上传总开关已关闭，进行中的任务已暂停', 'ok');
    } catch (err) {
      setBanner(err.message, 'error');
      renderSettings();
    }
  };
  el('storageAutoUpload').onchange = async () => {
    try {
      await saveSettings({ auto_upload: el('storageAutoUpload').checked });
      setBanner(el('storageAutoUpload').checked ? '已开启录制完成后自动上传到默认目标' : '已关闭录制后自动上传', 'ok');
    } catch (err) {
      setBanner(err.message, 'error');
      renderSettings();
    }
  };
  el('storageDefaultTarget').onchange = async () => {
    try {
      await saveSettings({ default_target_id: el('storageDefaultTarget').value || null });
    } catch (err) {
      setBanner(err.message, 'error');
    }
  };
  el('storageUploadMode').onchange = async () => {
    try {
      await saveSettings({ default_upload_mode: el('storageUploadMode').value });
    } catch (err) {
      setBanner(err.message, 'error');
    }
  };
}
