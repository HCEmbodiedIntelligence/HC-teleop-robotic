import {
  $,
  $$,
  datasetFormat,
  profilesData,
} from './state.js';
import { api, toast } from './api.js';
import { datasetUnavailable, renderDatasetExportProgress } from './recording.js';

export let datasetsData = { files: [] };
export let datasetLoading = false;
export let datasetPollTimer = null;
export const datasetFormatLabels = {mcap: 'MCAP', lerobot: 'LeRobot', bundle: 'MCAP＋MP4＋MKV'};
export const DATASET_QUALITY_LABELS = {good: '合格', review: '待复查', discard: '废弃'};
export const DATASET_PRESET_TAGS = ['高质量', '待复查', 'DAgger', '测试', '异常'];
export const datasetFilters = {
  query: '',
  robot: '',
  status: '',
  tag: '',
  duration: '',
  time: '',
  dateFrom: '',
  dateTo: '',
  sort: 'time_desc',
};
export let datasetEditTags = [];
export let currentEditDataset = null;
export let currentDetailDataset = null;
export let batchEditTargets = [];

// Job metadata stays small; archives are streamed by the browser, never held in JS memory.
export const datasetDownloadJobs = new Map();
export const datasetDownloadStorageKey = 'dataset-download-jobs-v1';
export let datasetDownloadPollTimer = null;
export let datasetDownloadPolling = false;
export const datasetDownloadTerminal = new Set(['completed', 'cancelled', 'error']);
export const datasetDownloadAutoCloseMs = 5000;

export function dismissDatasetDownloadJob(entry) {
  if (!entry) return;
  if (entry.dismissTimer && typeof clearTimeout !== 'undefined') clearTimeout(entry.dismissTimer);
  entry.dismissTimer = null;
  entry.frame?.remove();
  entry.elements?.card?.remove();
  datasetDownloadJobs.delete(entry.job.id);
  const panel = $('#datasetDownloadPanel');
  if (panel) panel.hidden = !datasetDownloadJobs.size;
  saveDatasetDownloadJobs();
}

export function datasetDownloadBytes(value) {
  let size = Math.max(0, Number(value) || 0), unit = 0;
  const units = ['B', 'KB', 'MB', 'GB', 'TB'];
  while (size >= 1024 && unit < units.length - 1) { size /= 1024; unit++; }
  return `${size.toFixed(unit ? 1 : 0)} ${units[unit]}`;
}

export function saveDatasetDownloadJobs() {
  try {
    sessionStorage.setItem(datasetDownloadStorageKey, JSON.stringify([...datasetDownloadJobs.values()].map(entry => ({
      job: entry.job, filenames: entry.filenames, single: entry.single, downloadStarted: entry.downloadStarted, expired: entry.expired,
    }))));
  } catch (_) { /* Storage may be unavailable in private browsing. */ }
}

export function renderDatasetDownloadJob(entry) {
  const panel = $('#datasetDownloadPanel'), list = $('#datasetDownloadJobs');
  if (!panel || !list) return;
  panel.hidden = false;
  if (!entry.elements) {
    const card = document.createElement('article'); card.className = 'dataset-download-job';
    const heading = document.createElement('strong'); heading.className = 'dataset-download-name';
    const stage = document.createElement('span'); stage.className = 'dataset-download-stage';
    stage.setAttribute('aria-live', 'polite'); stage.setAttribute('aria-atomic', 'true');
    const progress = document.createElement('progress'); progress.max = 100;
    progress.setAttribute('aria-label', '下载任务进度');
    const details = document.createElement('span'); details.className = 'dataset-download-details';
    const current = document.createElement('span'); current.className = 'dataset-download-current';
    const message = document.createElement('span'); message.className = 'dataset-download-message';
    message.setAttribute('role', 'status');
    const actions = document.createElement('div'); actions.className = 'dataset-download-actions';
    const cancel = document.createElement('button'); cancel.type = 'button'; cancel.className = 'btn-sm';
    cancel.onclick = () => cancelDatasetDownload(entry);
    const retry = document.createElement('button'); retry.type = 'button'; retry.className = 'btn-sm';
    retry.onclick = () => {
      if (entry.job.state === 'ready') return launchDatasetDownload(entry, true);
      return retryDatasetDownload(entry);
    };
    const dismiss = document.createElement('button'); dismiss.type = 'button'; dismiss.className = 'btn-sm';
    dismiss.textContent = '收起';
    dismiss.onclick = () => dismissDatasetDownloadJob(entry);
    actions.append(cancel, retry, dismiss);
    card.append(heading, stage, progress, details, current, message, actions); list.prepend(card);
    panel.scrollTop = 0; // Reveal the newest task inside the floating panel; never move the page.
    entry.elements = {card, heading, stage, progress, details, current, message, cancel, retry, dismiss};
  }
  const job = entry.job, el = entry.elements;
  const transfer = job.state === 'downloading' || job.state === 'completed';
  const total = transfer ? Number(job.archive_size) || 0 : Number(job.bytes_total) || 0;
  const done = transfer ? Number(job.bytes_sent) || 0 : Number(job.bytes_done) || 0;
  const percent = Math.max(0, Math.min(100, transfer && total ? done / total * 100 : Number(job.percent) || 0));
  const labels = {queued:'等待打包', scanning:'扫描文件', packing:'打包中', ready:'等待浏览器下载',
    downloading:'传输到浏览器', completed:'服务器传输结束', cancelling:'正在取消', cancelled:'已取消', error:'下载失败'};
  const stage = `${labels[job.state] || job.stage || '准备下载'}${job.stage && !['completed', 'cancelled', 'error'].includes(job.state) ? ` · ${job.stage}` : ''}`;
  el.heading.textContent = job.filename || `${job.selection_count || entry.filenames?.length || 1} 个数据集`;
  if (el.stage.textContent !== stage) el.stage.textContent = stage;
  if (['queued', 'scanning'].includes(job.state)) el.progress.removeAttribute('value');
  else el.progress.value = percent;
  el.progress.setAttribute('aria-valuetext', `${labels[job.state] || '下载'} ${percent.toFixed(1)}%`);
  el.details.textContent = `${percent.toFixed(1)}% · ${datasetDownloadBytes(done)} / ${total ? datasetDownloadBytes(total) : '待统计'} · ${job.files_done || 0} / ${job.files_total || 0} 个文件`;
  el.current.textContent = job.current_file || '';
  el.current.hidden = !job.current_file;
  el.message.textContent = entry.requestError || job.error || (job.state === 'completed'
    ? '服务器已完成发送，请在浏览器下载列表确认保存结果（5 秒后自动关闭）。'
    : job.state === 'ready' && entry.downloadStarted ? '已请求浏览器下载；若未开始，请点击“重试下载”。' : '');
  el.message.hidden = !el.message.textContent;
  el.card.classList?.toggle('failed', Boolean(entry.requestError || job.state === 'error'));
  el.cancel.hidden = datasetDownloadTerminal.has(job.state);
  el.cancel.disabled = entry.cancelPending || job.state === 'cancelling';
  el.cancel.textContent = el.cancel.disabled ? '正在取消…' : job.state === 'downloading' ? '取消传输' : '取消下载';
  el.retry.hidden = !(job.state === 'ready' || (datasetDownloadTerminal.has(job.state) && !entry.expired));
  el.retry.disabled = Boolean(entry.retryPending);
  el.retry.textContent = ['ready', 'completed'].includes(job.state) ? '重试下载' : '重新打包';
  el.dismiss.hidden = !datasetDownloadTerminal.has(job.state);
}

export function launchDatasetDownload(entry, force = false) {
  if (entry.cancelPending || !entry.job.download_url || (entry.downloadStarted && !force)) return;
  // A hidden frame preserves native Content-Disposition downloads for multi-GB files.
  // Do not infer completion from iframe load: only server byte counters describe transfer.
  if (!entry.frame) {
    entry.frame = document.createElement('iframe'); entry.frame.hidden = true;
    entry.frame.title = '数据集文件下载'; document.body.append(entry.frame);
  }
  entry.downloadStarted = true; entry.requestError = '';
  saveDatasetDownloadJobs();
  entry.frame.src = entry.job.download_url;
  renderDatasetDownloadJob(entry);
  scheduleDatasetDownloadPolling();
}

export function acceptDatasetDownloadJob(job, metadata = {}) {
  if (!job?.id) return;
  let entry = datasetDownloadJobs.get(job.id);
  // A poll started before cancellation/completion must not revive the same task.
  if (entry && datasetDownloadTerminal.has(entry.job.state) && !datasetDownloadTerminal.has(job.state)) return entry;
  if (!entry) { entry = {job, ...metadata}; datasetDownloadJobs.set(job.id, entry); }
  entry.job = job;
  renderDatasetDownloadJob(entry);
  saveDatasetDownloadJobs();
  if (job.state === 'completed') {
    if (!entry.dismissTimer && typeof setTimeout !== 'undefined') {
      entry.dismissTimer = setTimeout(() => {
        entry.dismissTimer = null;
        dismissDatasetDownloadJob(entry);
      }, datasetDownloadAutoCloseMs);
    }
  } else if (entry.dismissTimer && typeof clearTimeout !== 'undefined') {
    clearTimeout(entry.dismissTimer);
    entry.dismissTimer = null;
  }
  if (job.state === 'ready') launchDatasetDownload(entry);
  return entry;
}

export function scheduleDatasetDownloadPolling(delay = 500) {
  if (datasetDownloadPollTimer !== null || typeof setTimeout === 'undefined') return;
  if (![...datasetDownloadJobs.values()].some(entry => !datasetDownloadTerminal.has(entry.job.state))) return;
  datasetDownloadPollTimer = setTimeout(() => {
    datasetDownloadPollTimer = null; pollDatasetDownloadJobs();
  }, delay);
}

export async function pollDatasetDownloadJobs() {
  if (datasetDownloadPolling) return;
  datasetDownloadPolling = true;
  try {
    await Promise.all([...datasetDownloadJobs.values()].filter(entry => !datasetDownloadTerminal.has(entry.job.state)).map(async entry => {
      try {
        const result = await api(`/api/recordings/download-jobs/${encodeURIComponent(entry.job.id)}`);
        entry.requestError = ''; acceptDatasetDownloadJob(result.job);
      } catch (error) {
        if (error.status === 404) {
          entry.expired = true; entry.requestError = '';
          acceptDatasetDownloadJob({...entry.job, state: 'error', error: '下载任务已失效，请重新选择数据集下载。'});
        } else {
          entry.requestError = `进度读取失败，将自动重试：${error.message}`; renderDatasetDownloadJob(entry);
        }
      }
    }));
  } finally { datasetDownloadPolling = false; scheduleDatasetDownloadPolling(); }
}

export async function startDatasetDownload(filenames, single = false) {
  if (!filenames?.length) return;
  try {
    const result = await api('/api/recordings/download-jobs', {
      method: 'POST', body: JSON.stringify({filenames, single}),
    });
    if (!result.job?.id) throw new Error('服务器未返回下载任务');
    acceptDatasetDownloadJob(result.job);
    scheduleDatasetDownloadPolling();
  } catch (error) {
    acceptDatasetDownloadJob({id: `local-${Date.now()}`, state: 'error', error: error.message,
      selection_count: filenames.length}, {filenames: [...filenames], single});
    toast(`创建下载任务失败：${error.message}`, true);
  }
}

export async function retryDatasetDownload(entry) {
  if (entry.retryPending) return;
  // A create failure has no server job; only that small local entry keeps its selection.
  if (entry.filenames?.length) return startDatasetDownload(entry.filenames, entry.single);
  entry.retryPending = true; entry.requestError = ''; renderDatasetDownloadJob(entry);
  try {
    const result = await api(`/api/recordings/download-jobs/${encodeURIComponent(entry.job.id)}/retry`, {method: 'POST'});
    if (!result.job?.id) throw new Error('服务器未返回下载任务');
    acceptDatasetDownloadJob(result.job); scheduleDatasetDownloadPolling();
  } catch (error) { entry.requestError = `重试失败：${error.message}`; }
  finally { entry.retryPending = false; renderDatasetDownloadJob(entry); }
}

export async function cancelDatasetDownload(entry) {
  if (entry.cancelPending || datasetDownloadTerminal.has(entry.job.state)) return;
  entry.cancelPending = true; entry.requestError = ''; renderDatasetDownloadJob(entry);
  try {
    const result = await api(`/api/recordings/download-jobs/${encodeURIComponent(entry.job.id)}/cancel`, {method: 'POST'});
    // Stop this page's native request as well as the server packer/stream.
    if (entry.frame) entry.frame.src = 'about:blank';
    acceptDatasetDownloadJob(result.job);
  } catch (error) { entry.requestError = `取消失败，请重试：${error.message}`; }
  finally { entry.cancelPending = false; renderDatasetDownloadJob(entry); scheduleDatasetDownloadPolling(); }
}

export async function restoreDatasetDownloadJobs() {
  if (!$('#datasetDownloadPanel')) return;
  try {
    const stored = JSON.parse(sessionStorage.getItem(datasetDownloadStorageKey) || '[]');
    for (const entry of Array.isArray(stored) ? stored : []) {
      // Wait for a fresh server snapshot before launching a restored ready job.
      if (!entry.job?.id) continue;
      datasetDownloadJobs.set(entry.job.id, entry); renderDatasetDownloadJob(entry);
    }
  } catch (_) {}
  const restoredIds = new Set(datasetDownloadJobs.keys());
  try {
    const result = await api('/api/recordings/download-jobs');
    const currentIds = new Set((result.jobs || []).map(job => job.id));
    for (const id of restoredIds) {
      const entry = datasetDownloadJobs.get(id);
      if (entry && !entry.filenames?.length && !currentIds.has(entry.job.id)) {
        if (entry.job.state === 'completed') {
          acceptDatasetDownloadJob(entry.job);
        } else if (!datasetDownloadTerminal.has(entry.job.state)) {
          entry.expired = true;
          acceptDatasetDownloadJob({...entry.job, state: 'error', error: '下载任务已失效，请重新选择数据集下载。'});
        }
      }
    }
    for (const job of result.jobs || []) {
      if (restoredIds.has(job.id) && datasetDownloadJobs.has(job.id)) acceptDatasetDownloadJob(job);
    }
  } catch (_) { /* Tracked jobs retry through the per-job polling endpoint. */ }
  scheduleDatasetDownloadPolling();
}

export function datasetPageVisible() {
  return typeof location !== 'undefined' && location.hash === '#datasets' && document.visibilityState === 'visible';
}

export function updateDatasetPolling(page) {
  if (datasetPollTimer !== null) clearTimeout(datasetPollTimer);
  datasetPollTimer = null;
  if (page !== 'datasets' || document.visibilityState !== 'visible') return;
  loadDatasets();
}

export function scheduleDatasetPolling(files, failed=false) {
  if (datasetPollTimer !== null) clearTimeout(datasetPollTimer);
  datasetPollTimer = null;
  if (!datasetPageVisible()) return;
  const busy = files.some(file => file.is_current || file.export_state === 'exporting' || file.inspection_pending);
  datasetPollTimer = setTimeout(() => {
    datasetPollTimer = null;
    if (datasetPageVisible()) loadDatasets();
  }, failed ? 5000 : busy ? 2000 : 30000);
}

export function renderDatasetFormatTabs(counts={}) {
  const values = {mcap: counts.mcap || 0, lerobot: counts.lerobot || 0, bundle: counts.bundle || 0};
  if ($('#datasetMcapCount')) $('#datasetMcapCount').textContent = values.mcap;
  if ($('#datasetLerobotCount')) $('#datasetLerobotCount').textContent = values.lerobot;
  if ($('#datasetBundleCount')) $('#datasetBundleCount').textContent = values.bundle;
  $$('[data-dataset-format]').forEach(button => {
    const active = button.dataset.datasetFormat === datasetFormat;
    button.classList.toggle('active', active);
    button.setAttribute('aria-selected', String(active));
    if (button.dataset.datasetFormat === 'bundle') button.hidden = values.bundle === 0;
  });
  if ($('#datasetsTitle')) $('#datasetsTitle').textContent = `${datasetFormatLabels[datasetFormat]} 数据集`;
}


export function isLeRobotDataset(file) {
  return String(file.format || '').toLowerCase().startsWith('lerobot');
}

export function datasetFormatBadge(file) {
  if (isLeRobotDataset(file)) return 'LeRobot';
  if (file.format === 'CAPTURE_BUNDLE') {
    const hasMkv = Boolean(file.has_depth_mkv)
      || (Array.isArray(file.videos) && file.videos.some(v => String(v.path || '').endsWith('.mkv')));
    return hasMkv ? 'MCAP＋MP4＋MKV' : 'MCAP＋MP4';
  }
  return file.format || 'MCAP';
}

export function formatDaggerSummary(file) {
  if (!file?.is_dagger) return '';
  const count = Number(file.dagger_takeover_count || 0);
  const sec = Number(file.dagger_takeover_sec || 0);
  return count > 0 ? `DAgger（${count} 次接管，共 ${sec.toFixed(1)}s）` : 'DAgger（0 次接管）';
}

export function createDaggerBadge(file) {
  if (!file?.is_dagger) return null;
  const badge = document.createElement('span');
  badge.className = 'tag dagger-tag';
  badge.style.cssText = 'font-size:11px;font-weight:600;background:rgba(245,158,11,0.16);color:#b45309;border:1px solid rgba(245,158,11,0.45);';
  const count = Number(file.dagger_takeover_count || 0);
  badge.textContent = count > 0 ? `DAgger · ${count}次接管` : 'DAgger';
  const intervals = Array.isArray(file.dagger_intervals) ? file.dagger_intervals : [];
  const detail = intervals
    .filter(iv => iv && iv.start_offset_s !== null && iv.end_offset_s !== null)
    .map(iv => `${Number(iv.start_offset_s).toFixed(1)}s–${Number(iv.end_offset_s).toFixed(1)}s`)
    .join(', ');
  badge.title = detail ? `${formatDaggerSummary(file)}：${detail}` : formatDaggerSummary(file);
  return badge;
}

export function datasetIdentifier(file) {
  return file.id || file.filename;
}

export async function fetchDatasetDetails(file) {
  const result = await api(`/api/recordings?format=${encodeURIComponent(datasetFormat)}&identifier=${encodeURIComponent(datasetIdentifier(file))}`);
  return result.files?.[0] || file;
}

export function datasetSummaryValues(file) {
  const profile = file.profile_display_name || file.profile_id || file.robot_name || (file.inspection_pending ? '分析中…' : '未知（旧数据）');
  const qualityLabel = DATASET_QUALITY_LABELS[file.quality] || '';
  if (isLeRobotDataset(file)) return [
    ['机器人', profile], ['数据大小', file.size_human || '--'],
    ['时长', file.duration_human || '--'], ['总帧数', String(file.frames ?? file.total_frames ?? 0)],
    ['Episode', String(file.total_episodes ?? 0)], ['采样帧率', `${file.fps || 0} FPS`],
    ['相机', `${file.camera_count || 0} 路`],
    ['任务', (file.tasks || (file.task ? [file.task] : [])).join('；') || '--'],
    ...(qualityLabel ? [['数据质量', qualityLabel]] : []),
  ];
  return [
    ['机器人', profile], ['文件大小', file.size_human || '--'],
    ['录制时长', file.duration_human || '--'],
    ['保存格式', datasetFormatBadge(file)],
    ...(file.is_dagger ? [['录制模式', formatDaggerSummary(file)]] : []),
    ['总消息数', file.message_count ? `${file.message_count.toLocaleString()} 条` : '--'],
    ['总平均吞吐', file.avg_rate_hz ? `${file.avg_rate_hz} msg/s` : '--'],
    ...(file.task ? [['任务', file.task]] : []),
    ...(qualityLabel ? [['数据质量', qualityLabel]] : []),
  ];
}

export function renderDatasetVideos(file) {
  const panel = $('#datasetDetailVideos');
  if (!panel) return;
  const previousVideo = panel.querySelector?.('video');
  previousVideo?.pause();
  panel.textContent = '';
  const videos = file.videos || [];
  panel.hidden = (!isLeRobotDataset(file) && file.format !== 'CAPTURE_BUNDLE') || !videos.length;
  if (panel.hidden) return;
  const playableVideos = videos.filter(
    item => item.playable !== false && !String(item.path || '').endsWith('.mkv')
  );
  const losslessVideos = videos.filter(
    item => item.playable === false || String(item.path || '').endsWith('.mkv')
  );
  if (playableVideos.length) {
    const label = document.createElement('label');
    label.textContent = '相机视频';
    const select = document.createElement('select');
    select.setAttribute('aria-label', '选择相机视频');
    for (const item of playableVideos) {
      const option = document.createElement('option');
      option.value = item.url;
      option.textContent = item.feature;
      select.append(option);
    }
    const video = document.createElement('video');
    video.controls = true;
    video.preload = 'auto';
    video.style.cssText = 'display:block;width:100%;max-height:320px;margin-top:12px;background:#111;';
    video.src = playableVideos[0].url;
    select.onchange = () => { video.pause(); video.src = select.value; video.load(); };
    label.append(select);
    panel.append(label, video);
    const dialog = $('#datasetDetailDialog');
    if (dialog) dialog.onclose = () => video.pause();
  }
  if (losslessVideos.length) {
    const note = document.createElement('div');
    note.style.cssText = 'margin-top:10px;font-size:12px;color:var(--muted,#94a3b8);display:flex;flex-direction:column;gap:4px;';
    for (const item of losslessVideos) {
      const row = document.createElement('div');
      const link = document.createElement('a');
      link.href = item.url;
      link.download = '';
      link.textContent = `下载无损深度 MKV (${item.feature})`;
      row.append(link, ' · FFV1 16-bit 无损（浏览器不支持直接播放，可用 VLC / Python 读取）');
      note.append(row);
    }
    panel.append(note);
  }
}


export function updateSelectedDatasetCount() {
  const checked = $$('#datasetRows input[type=checkbox]:checked');
  const count = checked.length;
  if ($('#selectedDatasetCount')) $('#selectedDatasetCount').textContent = count;
  if ($('#batchEditDatasets')) $('#batchEditDatasets').disabled = count === 0;
  if ($('#batchDeleteDatasets')) $('#batchDeleteDatasets').disabled = count === 0;
  if ($('#batchDownloadDatasets')) $('#batchDownloadDatasets').disabled = count === 0;
  if ($('#batchUploadDatasets')) $('#batchUploadDatasets').disabled = count === 0;
  if ($('#batchConvertLerobot')) $('#batchConvertLerobot').disabled = !checked.some(cb => cb.dataset.convertible === 'true');
  const all = $$('#datasetRows input[type=checkbox]:not(:disabled)');
  if ($('#selectAllDatasets')) {
    $('#selectAllDatasets').checked = all.length > 0 && checked.length === all.length;
    $('#selectAllDatasets').indeterminate = checked.length > 0 && checked.length < all.length;
  }
}

export function initDatasetMarqueeSelection() {
  const tableWrap = document.querySelector('#datasets .table-wrap');
  const tbody = document.querySelector('#datasetRows');
  if (!tableWrap || !tbody) return;

  // 创建全局选框 DOM 元素
  let box = document.getElementById('datasetMarqueeBox');
  if (!box) {
    box = document.createElement('div');
    box.id = 'datasetMarqueeBox';
    box.className = 'marquee-selection-box';
    const badge = document.createElement('span');
    badge.className = 'marquee-count-badge';
    badge.style.display = 'none';
    box.appendChild(badge);
    document.body.appendChild(box);
  }
  const badge = box.querySelector('.marquee-count-badge');

  let isMouseDown = false;
  let isDragging = false;
  let startPageX = 0;
  let startPageY = 0;
  let lastClientX = 0;
  let lastClientY = 0;
  let lastKeyStates = { isCtrlOrMeta: false, isShift: false, isAlt: false };
  let initialStates = new Map();
  let scrollRafId = null;
  let scrollSpeedY = 0;

  // 垂直平滑滚动统一辅助函数（优先 tableWrap，否则 window）
  function scrollVertically(delta) {
    if (tableWrap.scrollHeight > tableWrap.clientHeight + 4 && tableWrap.clientHeight > 0) {
      const oldTop = tableWrap.scrollTop;
      tableWrap.scrollTop += delta;
      if (Math.abs(tableWrap.scrollTop - oldTop) > 0.5) {
        return;
      }
    }
    window.scrollBy({ top: delta, left: 0, behavior: 'instant' });
  }

  // 支持复选框 Shift 范围点击多选
  let lastClickedCheckbox = null;
  tbody.addEventListener('click', (e) => {
    const cb = e.target.closest('input[type="checkbox"]');
    if (!cb || cb.disabled || !tbody.contains(cb)) return;

    if (e.shiftKey && lastClickedCheckbox && lastClickedCheckbox !== cb && tbody.contains(lastClickedCheckbox)) {
      const allCbs = Array.from(tbody.querySelectorAll('input[type="checkbox"]:not(:disabled)'));
      const start = allCbs.indexOf(lastClickedCheckbox);
      const end = allCbs.indexOf(cb);
      if (start !== -1 && end !== -1) {
        const min = Math.min(start, end);
        const max = Math.max(start, end);
        const targetState = cb.checked;
        for (let i = min; i <= max; i++) {
          allCbs[i].checked = targetState;
        }
        updateSelectedDatasetCount();
      }
    }
    lastClickedCheckbox = cb;
  });

  // 拖动时靠近边缘自动滚动
  function startAutoScroll(clientY) {
    const winH = window.innerHeight;
    const margin = 40;
    const maxSpeed = 16;

    if (clientY > winH - margin) {
      const factor = Math.min(1, (clientY - (winH - margin)) / margin);
      scrollSpeedY = Math.max(3, maxSpeed * factor);
    } else if (clientY < margin && clientY > 0) {
      const factor = Math.min(1, (margin - clientY) / margin);
      scrollSpeedY = -Math.max(3, maxSpeed * factor);
    } else {
      scrollSpeedY = 0;
    }

    if (scrollSpeedY !== 0 && !scrollRafId) {
      const step = () => {
        if (scrollSpeedY !== 0) {
          scrollVertically(scrollSpeedY);
          updateSelection(lastClientX, lastClientY, lastKeyStates.isCtrlOrMeta, lastKeyStates.isShift, lastKeyStates.isAlt);
          scrollRafId = requestAnimationFrame(step);
        } else {
          scrollRafId = null;
        }
      };
      scrollRafId = requestAnimationFrame(step);
    } else if (scrollSpeedY === 0 && scrollRafId) {
      cancelAnimationFrame(scrollRafId);
      scrollRafId = null;
    }
  }

  function stopAutoScroll() {
    if (scrollRafId) {
      cancelAnimationFrame(scrollRafId);
      scrollRafId = null;
    }
    scrollSpeedY = 0;
  }

  // 选区更新与相交判定（基于文档绝对坐标 + 视口转换，支持滚动时选框跟随拓展）
  function updateSelection(curClientX, curClientY, isCtrlOrMeta = false, isShift = false, isAlt = false) {
    const scrollX = window.scrollX || document.documentElement.scrollLeft || 0;
    const scrollY = window.scrollY || document.documentElement.scrollTop || 0;

    const curPageX = curClientX + scrollX;
    const curPageY = curClientY + scrollY;

    const docX1 = Math.min(startPageX, curPageX);
    const docY1 = Math.min(startPageY, curPageY);
    const docX2 = Math.max(startPageX, curPageX);
    const docY2 = Math.max(startPageY, curPageY);

    // 转换为视口坐标供 fixed 选框和 getBoundingClientRect 比对
    const viewX1 = docX1 - scrollX;
    const viewY1 = docY1 - scrollY;
    const viewX2 = docX2 - scrollX;
    const viewY2 = docY2 - scrollY;

    box.style.left = `${viewX1}px`;
    box.style.top = `${viewY1}px`;
    box.style.width = `${viewX2 - viewX1}px`;
    box.style.height = `${viewY2 - viewY1}px`;

    let inBoxCount = 0;
    let changed = false;

    const rows = Array.from(tbody.querySelectorAll('tr'));
    rows.forEach(row => {
      const cb = row.querySelector('input[type="checkbox"]');
      if (!cb || cb.disabled) return;

      const rect = row.getBoundingClientRect();
      const intersects = !(
        viewX2 < rect.left ||
        viewX1 > rect.right ||
        viewY2 < rect.top ||
        viewY1 > rect.bottom
      );

      if (intersects) {
        inBoxCount++;
      }

      const initChecked = initialStates.get(cb) || false;
      let targetChecked;

      if (isAlt) {
        // Alt 模式：选框内的取消选中，选框外的保持初始
        targetChecked = intersects ? false : initChecked;
      } else if (isCtrlOrMeta) {
        // Ctrl/Cmd 模式：选框内的反选，选框外的保持初始
        targetChecked = intersects ? !initChecked : initChecked;
      } else {
        // 默认模式（普通拖选或 Shift 拖选）：选框内的追加选中，选框外的保持初始
        targetChecked = intersects ? true : initChecked;
      }

      if (cb.checked !== targetChecked) {
        cb.checked = targetChecked;
        changed = true;
      }
    });

    if (badge) {
      if (inBoxCount > 0) {
        badge.textContent = isAlt ? `已框选 ${inBoxCount} 项 (取消)` : isCtrlOrMeta ? `已框选 ${inBoxCount} 项 (反选)` : `已框选 ${inBoxCount} 项`;
        badge.style.display = 'block';
      } else {
        badge.style.display = 'none';
      }
    }

    if (changed) {
      updateSelectedDatasetCount();
    }
  }

  function onMouseMove(e) {
    if (!isMouseDown) return;

    lastClientX = e.clientX;
    lastClientY = e.clientY;
    lastKeyStates = {
      isCtrlOrMeta: e.ctrlKey || e.metaKey,
      isShift: e.shiftKey,
      isAlt: e.altKey
    };

    const scrollX = window.scrollX || document.documentElement.scrollLeft || 0;
    const scrollY = window.scrollY || document.documentElement.scrollTop || 0;
    const dx = (e.clientX + scrollX) - startPageX;
    const dy = (e.clientY + scrollY) - startPageY;

    if (!isDragging) {
      if (Math.hypot(dx, dy) >= 6) {
        isDragging = true;
        window.getSelection()?.removeAllRanges();
        document.body.classList.add('marquee-selecting');
        box.style.display = 'block';
      } else {
        return;
      }
    }

    e.preventDefault();
    startAutoScroll(e.clientY);
    updateSelection(e.clientX, e.clientY, lastKeyStates.isCtrlOrMeta, lastKeyStates.isShift, lastKeyStates.isAlt);
  }

  function onMouseUp() {
    if (!isMouseDown) return;
    isMouseDown = false;

    stopAutoScroll();
    document.removeEventListener('mousemove', onMouseMove);
    document.removeEventListener('mouseup', onMouseUp);

    if (isDragging) {
      isDragging = false;
      window.getSelection()?.removeAllRanges();
      document.body.classList.remove('marquee-selecting');
      box.style.display = 'none';

      // 阻止松开鼠标后可能触发的点击事件（防误触）
      const preventClick = (clickEvent) => {
        clickEvent.stopPropagation();
        clickEvent.preventDefault();
      };
      window.addEventListener('click', preventClick, { capture: true, once: true });
      setTimeout(() => {
        window.removeEventListener('click', preventClick, { capture: true });
      }, 100);

      updateSelectedDatasetCount();
    }
  }

  tableWrap.addEventListener('selectstart', (e) => {
    // 阻止表格区域触发浏览器原生文本选中
    e.preventDefault();
  });

  tableWrap.addEventListener('mousedown', (e) => {
    if (e.button !== 0) return; // 仅限鼠标左键

    // 排除除 checkbox 以外的交互元素（按钮、下拉、输入框、链接等）
    const nonCheckboxInteractive = e.target.closest('button, select, textarea, a, video, summary, input:not([type="checkbox"])');
    if (nonCheckboxInteractive) return;

    // 表头 thead 不触发框选
    if (e.target.closest('thead')) return;

    // 操作列（最后一列）通常全是按钮，避免误触
    const td = e.target.closest('td');
    if (td && td.matches(':last-child')) return;

    const allCbs = tbody.querySelectorAll('input[type="checkbox"]:not(:disabled)');
    if (allCbs.length === 0) return;

    // 彻底清除并阻止任何可能的浏览器原生文字选择
    window.getSelection()?.removeAllRanges();
    if (!e.target.closest('input[type="checkbox"]')) {
      e.preventDefault();
    }

    isMouseDown = true;
    isDragging = false;

    const scrollX = window.scrollX || document.documentElement.scrollLeft || 0;
    const scrollY = window.scrollY || document.documentElement.scrollTop || 0;
    startPageX = e.clientX + scrollX;
    startPageY = e.clientY + scrollY;
    lastClientX = e.clientX;
    lastClientY = e.clientY;
    lastKeyStates = {
      isCtrlOrMeta: e.ctrlKey || e.metaKey,
      isShift: e.shiftKey,
      isAlt: e.altKey
    };

    initialStates.clear();
    allCbs.forEach(cb => {
      initialStates.set(cb, cb.checked);
    });

    document.addEventListener('mousemove', onMouseMove);
    document.addEventListener('mouseup', onMouseUp);
  });

  // 处理滚轮滚动事件（阻止 Ctrl 缩放 / Shift 横滚，平滑垂直滚动表格或页面）
  function handleWheel(e) {
    const datasetsPage = document.getElementById('datasets');
    if (!datasetsPage || datasetsPage.classList.contains('hidden')) return;

    const inDatasets = datasetsPage.contains(e.target);
    if (!inDatasets && !isDragging && !isMouseDown) return;

    const isModifier = e.ctrlKey || e.metaKey || e.shiftKey;
    if (!isModifier && !isDragging && !isMouseDown) return;

    e.preventDefault();

    let delta = e.deltaY;
    // 按住 Shift 时部分浏览器将 deltaY 转入 deltaX，这里转回纵向位移
    if (e.shiftKey && (delta === 0 || Math.abs(e.deltaX) > Math.abs(delta))) {
      delta = e.deltaX;
    }

    if (e.deltaMode === 1) {
      delta *= 28;
    } else if (e.deltaMode === 2) {
      delta *= window.innerHeight || 600;
    }

    scrollVertically(delta);

    // 如果刚按下左键还没达到 6px 移动阈值，一滚动滚轮立即激活框选
    if (isMouseDown && !isDragging) {
      isDragging = true;
      window.getSelection()?.removeAllRanges();
      document.body.classList.add('marquee-selecting');
      box.style.display = 'block';
    }

    if (isDragging) {
      updateSelection(lastClientX, lastClientY, e.ctrlKey || e.metaKey, e.shiftKey, e.altKey);
    }
  }

  window.addEventListener('wheel', handleWheel, { passive: false });

  // 拖选过程中动态响应修饰键按下与松开
  window.addEventListener('keydown', (e) => {
    if (isDragging && (e.key === 'Control' || e.key === 'Shift' || e.key === 'Alt' || e.key === 'Meta')) {
      updateSelection(lastClientX, lastClientY, e.ctrlKey || e.metaKey, e.shiftKey, e.altKey);
    }
  });

  window.addEventListener('keyup', (e) => {
    if (isDragging && (e.key === 'Control' || e.key === 'Shift' || e.key === 'Alt' || e.key === 'Meta')) {
      updateSelection(lastClientX, lastClientY, e.ctrlKey || e.metaKey, e.shiftKey, e.altKey);
    }
  });

  window.addEventListener('blur', () => {
    if (isMouseDown || isDragging) {
      onMouseUp();
    }
  });
}

export function datasetRobotValue(file) {
  return String(file.profile_display_name || file.profile_id || file.robot_name || '').trim();
}

export function datasetRobotFilterKey(file) {
  return datasetRobotValue(file) || '__unknown__';
}

export const datasetBeijingTimeFormatter = new Intl.DateTimeFormat('en-GB', {
  timeZone: 'Asia/Shanghai', hourCycle: 'h23',
  year: 'numeric', month: '2-digit', day: '2-digit',
  hour: '2-digit', minute: '2-digit', second: '2-digit',
});

export function formatDatasetCreatedAt(file) {
  const raw = String(file.created_at || file.modified_at || '').trim();
  // The legacy MCAP and LeRobot strings already express the robot's Beijing wall time.
  const local = /^(\d{4}-\d{2}-\d{2})[ T](\d{2}:\d{2}:\d{2})(?:\.\d+)?$/.exec(raw);
  if (local) return `${local[1]} ${local[2]}`;

  if (!/(?:Z|[+-]\d{2}:\d{2})$/i.test(raw)) return '--';
  const timestamp = Date.parse(raw);
  if (!Number.isFinite(timestamp)) return '--';
  const parts = Object.fromEntries(datasetBeijingTimeFormatter.formatToParts(timestamp)
    .map(({type, value}) => [type, value]));
  return `${parts.year.padStart(4, '0')}-${parts.month}-${parts.day} ${parts.hour}:${parts.minute}:${parts.second}`;
}

export function datasetFileTimestampMs(file) {
  const ts = Number(file.timestamp);
  if (Number.isFinite(ts) && ts > 0) return ts * 1000;
  const raw = file.created_at || file.modified_at;
  if (!raw) return 0;
  const parsed = Date.parse(String(raw).replace(' ', 'T'));
  return Number.isFinite(parsed) ? parsed : 0;
}

export function localDateKey(ms) {
  if (!ms) return '';
  const date = new Date(ms);
  const year = date.getFullYear();
  const month = String(date.getMonth() + 1).padStart(2, '0');
  const day = String(date.getDate()).padStart(2, '0');
  return `${year}-${month}-${day}`;
}

export function hasActiveDatasetFilters(filters = datasetFilters) {
  return Boolean(
    (filters.query && filters.query.trim()) ||
    filters.robot ||
    filters.status ||
    filters.tag ||
    filters.duration ||
    filters.time ||
    (filters.sort && filters.sort !== 'time_desc')
  );
}

export function filterAndSortDatasets(files, filters = datasetFilters, nowMs = Date.now()) {
  const keywords = String(filters.query || '').trim().toLowerCase().split(/\s+/).filter(Boolean);
  const todayKey = localDateKey(nowMs);
  const dayMs = 86400 * 1000;

  const filtered = (files || []).filter(file => {
    if (keywords.length) {
      const haystack = [
        file.filename,
        file.id,
        file.task,
        ...(Array.isArray(file.tasks) ? file.tasks : []),
        file.notes,
        ...(Array.isArray(file.tags) ? file.tags : []),
        file.profile_display_name,
        file.profile_id,
        file.robot_name,
        file.detected_profile_display_name,
        file.robot_label,
        file.platform_recording?.binding?.task?.name,
        file.created_at,
        file.modified_at,
        DATASET_QUALITY_LABELS[file.quality] || '',
      ].filter(Boolean).join(' ').toLowerCase();
      if (!keywords.every(word => haystack.includes(word))) return false;
    }

    if (filters.robot && datasetRobotFilterKey(file) !== filters.robot) return false;

    if (filters.status) {
      const s = filters.status;
      if (s === 'marked' && !file.marked) return false;
      if (s === 'unmarked' && file.marked) return false;
      if (s === 'quality:good' && file.quality !== 'good') return false;
      if (s === 'quality:review' && file.quality !== 'review') return false;
      if (s === 'quality:discard' && file.quality !== 'discard') return false;
      if (s === 'quality:unset' && file.quality) return false;
      if (s === 'annotated' && !(file.task || file.notes || (Array.isArray(file.tags) && file.tags.length))) return false;
      if (s === 'ready' && datasetUnavailable(file)) return false;
      if (s === 'active' && !(file.is_current || file.export_state === 'exporting')) return false;
      if (s === 'error' && !['error', 'failed'].includes(file.export_state)) return false;
    }

    if (filters.tag) {
      const tags = Array.isArray(file.tags) ? file.tags : [];
      if (!tags.includes(filters.tag)) return false;
    }

    if (filters.duration) {
      if (file.is_current || file.inspection_pending) return false;
      const dur = Number(file.duration_sec);
      if (!Number.isFinite(dur)) return false;
      if (filters.duration === 'short' && !(dur < 10)) return false;
      if (filters.duration === 'medium' && !(dur >= 10 && dur < 60)) return false;
      if (filters.duration === 'long' && !(dur >= 60)) return false;
    }

    if (filters.time) {
      const ts = datasetFileTimestampMs(file);
      if (!ts) return false;
      if (filters.time === 'today' && localDateKey(ts) !== todayKey) return false;
      if (filters.time === '7d' && ts < nowMs - 7 * dayMs) return false;
      if (filters.time === '30d' && ts < nowMs - 30 * dayMs) return false;
      if (filters.time === 'custom') {
        const key = localDateKey(ts);
        if (filters.dateFrom && key < filters.dateFrom) return false;
        if (filters.dateTo && key > filters.dateTo) return false;
      }
    }

    return true;
  });

  const sortBy = filters.sort || 'time_desc';
  const sorted = filtered.slice();
  sorted.sort((a, b) => {
    if (sortBy === 'time_asc') return datasetFileTimestampMs(a) - datasetFileTimestampMs(b);
    if (sortBy === 'name_asc') return String(a.filename || '').localeCompare(String(b.filename || ''), 'zh-CN');
    if (sortBy === 'name_desc') return String(b.filename || '').localeCompare(String(a.filename || ''), 'zh-CN');
    if (sortBy === 'size_desc') return (Number(b.size_bytes) || 0) - (Number(a.size_bytes) || 0);
    if (sortBy === 'size_asc') return (Number(a.size_bytes) || 0) - (Number(b.size_bytes) || 0);
    if (sortBy === 'duration_desc') return (Number(b.duration_sec) || 0) - (Number(a.duration_sec) || 0);
    if (sortBy === 'duration_asc') return (Number(a.duration_sec) || 0) - (Number(b.duration_sec) || 0);
    if (sortBy === 'count_desc') return (Number(b.message_count ?? b.frames ?? 0) || 0) - (Number(a.message_count ?? a.frames ?? 0) || 0);
    return datasetFileTimestampMs(b) - datasetFileTimestampMs(a);
  });
  return sorted;
}

export function syncDatasetFilterControls() {
  if ($('#datasetSearchInput') && $('#datasetSearchInput').value !== datasetFilters.query) {
    $('#datasetSearchInput').value = datasetFilters.query;
  }
  if ($('#datasetFilterRobot')) $('#datasetFilterRobot').value = datasetFilters.robot;
  if ($('#datasetFilterStatus')) $('#datasetFilterStatus').value = datasetFilters.status;
  if ($('#datasetFilterTag')) $('#datasetFilterTag').value = datasetFilters.tag;
  if ($('#datasetFilterDuration')) $('#datasetFilterDuration').value = datasetFilters.duration;
  if ($('#datasetFilterTime')) $('#datasetFilterTime').value = datasetFilters.time;
  if ($('#datasetDateRange')) $('#datasetDateRange').hidden = datasetFilters.time !== 'custom';
  if ($('#datasetFilterDateFrom')) $('#datasetFilterDateFrom').value = datasetFilters.dateFrom;
  if ($('#datasetFilterDateTo')) $('#datasetFilterDateTo').value = datasetFilters.dateTo;
  if ($('#datasetSortSelect')) $('#datasetSortSelect').value = datasetFilters.sort;
  if ($('#datasetFilterReset')) $('#datasetFilterReset').hidden = !hasActiveDatasetFilters();
}

export function syncDatasetFilterOptions(files) {
  const robotSelect = $('#datasetFilterRobot');
  if (robotSelect) {
    const counts = new Map();
    for (const file of files || []) {
      const key = datasetRobotFilterKey(file);
      counts.set(key, (counts.get(key) || 0) + 1);
    }
    const keys = [...counts.keys()].sort((a, b) => {
      if (a === '__unknown__') return 1;
      if (b === '__unknown__') return -1;
      return a.localeCompare(b, 'zh-CN');
    });
    if (datasetFilters.robot && !counts.has(datasetFilters.robot)) keys.push(datasetFilters.robot);
    robotSelect.textContent = '';
    const allOpt = document.createElement('option');
    allOpt.value = '';
    allOpt.textContent = '全部机器人';
    robotSelect.append(allOpt);
    for (const key of keys) {
      const opt = document.createElement('option');
      opt.value = key;
      const label = key === '__unknown__' ? '未知（旧数据）' : key;
      const count = counts.get(key);
      opt.textContent = count ? `${label} (${count})` : label;
      robotSelect.append(opt);
    }
    robotSelect.value = datasetFilters.robot;
  }

  const tagSelect = $('#datasetFilterTag');
  if (tagSelect) {
    const tagCounts = new Map();
    for (const file of files || []) {
      for (const tag of Array.isArray(file.tags) ? file.tags : []) {
        tagCounts.set(tag, (tagCounts.get(tag) || 0) + 1);
      }
    }
    const tags = [...tagCounts.keys()].sort((a, b) => a.localeCompare(b, 'zh-CN'));
    if (datasetFilters.tag && !tagCounts.has(datasetFilters.tag)) tags.push(datasetFilters.tag);
    tagSelect.textContent = '';
    const allOpt = document.createElement('option');
    allOpt.value = '';
    allOpt.textContent = tags.length ? '全部标签' : '暂无标签';
    tagSelect.append(allOpt);
    for (const tag of tags) {
      const opt = document.createElement('option');
      opt.value = tag;
      const count = tagCounts.get(tag);
      opt.textContent = count ? `${tag} (${count})` : tag;
      tagSelect.append(opt);
    }
    tagSelect.value = datasetFilters.tag;
  }
}

export function resetDatasetFilters() {
  datasetFilters.query = '';
  datasetFilters.robot = '';
  datasetFilters.status = '';
  datasetFilters.tag = '';
  datasetFilters.duration = '';
  datasetFilters.time = '';
  datasetFilters.dateFrom = '';
  datasetFilters.dateTo = '';
  datasetFilters.sort = 'time_desc';
  syncDatasetFilterControls();
  renderDatasetTable();
}

export function updateDatasetEntryInCache(previousId, item) {
  if (!item || !Array.isArray(datasetsData.files)) return;
  const idx = datasetsData.files.findIndex(entry => datasetIdentifier(entry) === previousId);
  if (idx >= 0) {
    datasetsData.files[idx] = { ...datasetsData.files[idx], ...item };
  }
}

export async function toggleDatasetMark(file) {
  if (datasetUnavailable(file)) return;
  const id = datasetIdentifier(file);
  const nextMarked = !file.marked;
  try {
    const res = await api(`/api/recordings/${encodeURIComponent(id)}`, {
      method: 'PATCH',
      body: JSON.stringify({ marked: nextMarked }),
    });
    updateDatasetEntryInCache(id, res.item || { ...file, marked: nextMarked });
    syncDatasetFilterOptions(datasetsData.files || []);
    renderDatasetTable();
    toast(nextMarked ? `已星标：${file.filename}` : `已取消星标：${file.filename}`);
  } catch (error) {
    toast(`更新星标失败：${error.message}`, true);
  }
}

export function parseTagList(raw) {
  return String(raw || '')
    .split(/[,，\n]+/)
    .map(item => item.trim())
    .filter(Boolean);
}

export function populateDatasetDatalists() {
  const files = datasetsData.files || [];
  const taskList = $('#datasetTaskSuggestions');
  if (taskList) {
    taskList.textContent = '';
    const tasks = new Set();
    for (const file of files) {
      if (file.task) tasks.add(file.task);
    }
    for (const task of [...tasks].sort((a, b) => a.localeCompare(b, 'zh-CN'))) {
      const opt = document.createElement('option');
      opt.value = task;
      taskList.append(opt);
    }
  }
  const robotList = $('#datasetRobotSuggestions');
  if (robotList) {
    robotList.textContent = '';
    const robots = new Set();
    for (const profile of profilesData.profiles || []) {
      if (profile.display_name) robots.add(profile.display_name);
      if (profile.id) robots.add(profile.id);
    }
    for (const file of files) {
      const val = datasetRobotValue(file);
      if (val) robots.add(val);
    }
    for (const robot of [...robots].sort((a, b) => a.localeCompare(b, 'zh-CN'))) {
      const opt = document.createElement('option');
      opt.value = robot;
      robotList.append(opt);
    }
  }
}

export function renderDatasetEditTagChips() {
  const chipsWrap = $('#datasetEditTagChips');
  if (chipsWrap) {
    chipsWrap.textContent = '';
    if (!datasetEditTags.length) {
      const empty = document.createElement('span');
      empty.style.cssText = 'font-size:11px;color:var(--muted);align-self:center;';
      empty.textContent = '暂无标签，可在下方输入或点选常用标签';
      chipsWrap.append(empty);
    } else {
      for (const tag of datasetEditTags) {
        const chip = document.createElement('span');
        chip.className = 'dataset-tag-chip-edit';
        const text = document.createElement('span');
        text.textContent = tag;
        const removeBtn = document.createElement('button');
        removeBtn.type = 'button';
        removeBtn.textContent = '×';
        removeBtn.setAttribute('aria-label', `移除标签 ${tag}`);
        removeBtn.onclick = () => {
          datasetEditTags = datasetEditTags.filter(item => item !== tag);
          renderDatasetEditTagChips();
        };
        chip.append(text, removeBtn);
        chipsWrap.append(chip);
      }
    }
  }

  const suggestionsWrap = $('#datasetEditTagSuggestions');
  if (suggestionsWrap) {
    suggestionsWrap.textContent = '';
    const pool = new Set(DATASET_PRESET_TAGS);
    for (const file of datasetsData.files || []) {
      for (const tag of Array.isArray(file.tags) ? file.tags : []) pool.add(tag);
    }
    const existingKeys = new Set(datasetEditTags.map(tag => tag.toLowerCase()));
    const available = [...pool].filter(tag => !existingKeys.has(tag.toLowerCase()));
    if (available.length) {
      const label = document.createElement('span');
      label.textContent = '快捷标签：';
      suggestionsWrap.append(label);
      for (const tag of available.slice(0, 12)) {
        const btn = document.createElement('button');
        btn.type = 'button';
        btn.className = 'dataset-tag-chip';
        btn.textContent = `+ ${tag}`;
        btn.onclick = () => addDatasetEditTags(tag);
        suggestionsWrap.append(btn);
      }
    }
  }
}

export function addDatasetEditTags(raw) {
  const incoming = parseTagList(raw);
  if (!incoming.length) return;
  const seen = new Set(datasetEditTags.map(item => item.toLowerCase()));
  for (const tag of incoming) {
    const key = tag.toLowerCase();
    if (seen.has(key)) continue;
    if (datasetEditTags.length >= 20) {
      toast('最多支持 20 个标签', true);
      break;
    }
    datasetEditTags.push(tag.slice(0, 40));
    seen.add(key);
  }
  if ($('#datasetEditTagInput')) $('#datasetEditTagInput').value = '';
  renderDatasetEditTagChips();
}

export function openDatasetEditDialog(file) {
  if (!file || datasetUnavailable(file)) return;
  const dialog = $('#datasetEditDialog');
  if (!dialog) return;
  currentEditDataset = file;
  populateDatasetDatalists();

  const id = datasetIdentifier(file);
  const formatLabel = datasetFormatBadge(file);
  if ($('#datasetEditId')) $('#datasetEditId').value = id;
  if ($('#datasetEditTitle')) $('#datasetEditTitle').textContent = '编辑数据集信息';
  if ($('#datasetEditSubtitle')) $('#datasetEditSubtitle').textContent = `${formatLabel} · ${file.filename}`;
  if ($('#datasetEditFilename')) $('#datasetEditFilename').value = file.filename || '';
  if ($('#datasetEditFilenameHint')) {
    if (file.platform_recording?.binding) {
      $('#datasetEditFilenameHint').textContent = '该数据集已关联平台上传任务，不可重命名文件名，但可修改任务、标签、质量与备注。';
    } else if (!isLeRobotDataset(file) && file.format !== 'CAPTURE_BUNDLE' && String(file.filename || '').endsWith('.mcap')) {
      $('#datasetEditFilenameHint').textContent = 'MCAP 文件重命名时将自动保留 .mcap 后缀。';
    } else {
      $('#datasetEditFilenameHint').textContent = '支持重命名；不修改文件名时仅更新元信息。';
    }
  }
  if ($('#datasetEditTask')) $('#datasetEditTask').value = file.task || '';
  if ($('#datasetEditRobot')) {
    $('#datasetEditRobot').value = file.robot_label || '';
    const detected = file.detected_profile_display_name || file.profile_id || file.robot_name || '未知（旧数据）';
    $('#datasetEditRobot').placeholder = `留空则使用自动识别：${detected}`;
    if ($('#datasetEditRobotHint')) {
      $('#datasetEditRobotHint').textContent = `自动识别值：${detected}（留空可恢复默认）`;
    }
  }
  if ($('#datasetEditQuality')) $('#datasetEditQuality').value = file.quality || '';
  if ($('#datasetEditMarked')) $('#datasetEditMarked').checked = Boolean(file.marked);
  if ($('#datasetEditNotes')) $('#datasetEditNotes').value = file.notes || '';
  if ($('#datasetEditTagInput')) $('#datasetEditTagInput').value = '';
  if ($('#datasetEditError')) $('#datasetEditError').textContent = '';

  datasetEditTags = Array.isArray(file.tags) ? [...file.tags] : [];
  renderDatasetEditTagChips();
  dialog.showModal();
}

export async function saveDatasetEdit(event) {
  event?.preventDefault?.();
  if (!currentEditDataset) return;
  const dialog = $('#datasetEditDialog');
  const errorBox = $('#datasetEditError');
  const submitBtn = $('#saveDatasetEdit');
  if (errorBox) errorBox.textContent = '';

  // Commit any typed tag still sitting in the tag input before saving.
  const pendingTagText = $('#datasetEditTagInput')?.value?.trim();
  if (pendingTagText) addDatasetEditTags(pendingTagText);

  const id = $('#datasetEditId')?.value || datasetIdentifier(currentEditDataset);
  const newFilename = String($('#datasetEditFilename')?.value || '').trim();
  if (!newFilename) {
    if (errorBox) errorBox.textContent = '文件名不能为空';
    return;
  }

  const payload = {
    task: String($('#datasetEditTask')?.value || '').trim(),
    robot_label: String($('#datasetEditRobot')?.value || '').trim(),
    quality: String($('#datasetEditQuality')?.value || ''),
    marked: Boolean($('#datasetEditMarked')?.checked),
    tags: [...datasetEditTags],
    notes: String($('#datasetEditNotes')?.value || '').trim(),
  };
  if (newFilename !== currentEditDataset.filename) {
    payload.filename = newFilename;
  }

  if (submitBtn) submitBtn.disabled = true;
  try {
    const res = await api(`/api/recordings/${encodeURIComponent(id)}`, {
      method: 'PATCH',
      body: JSON.stringify(payload),
    });
    updateDatasetEntryInCache(id, res.item);
    currentEditDataset = null;
    dialog?.close?.();
    toast(res.renamed ? `已重命名并更新：${res.item?.filename || newFilename}` : `已保存数据集信息：${res.item?.filename || newFilename}`);
    await loadDatasets();
  } catch (error) {
    if (errorBox) errorBox.textContent = error.message;
    toast(`保存失败：${error.message}`, true);
  } finally {
    if (submitBtn) submitBtn.disabled = false;
  }
}

export function openDatasetBatchEditDialog() {
  const checked = $$('#datasetRows input[type=checkbox]:checked')
    .map(cb => cb.dataset.filename)
    .filter(Boolean);
  if (!checked.length) return;
  const dialog = $('#datasetBatchEditDialog');
  if (!dialog) return;
  batchEditTargets = checked;
  populateDatasetDatalists();
  if ($('#datasetBatchEditSubtitle')) {
    $('#datasetBatchEditSubtitle').textContent = `已选择 ${checked.length} 个数据集（保持“不修改”的字段不会变动）`;
  }
  if ($('#datasetBatchTaskMode')) $('#datasetBatchTaskMode').value = 'keep';
  if ($('#datasetBatchTaskValue')) { $('#datasetBatchTaskValue').value = ''; $('#datasetBatchTaskValue').hidden = true; }
  if ($('#datasetBatchRobotMode')) $('#datasetBatchRobotMode').value = 'keep';
  if ($('#datasetBatchRobotValue')) { $('#datasetBatchRobotValue').value = ''; $('#datasetBatchRobotValue').hidden = true; }
  if ($('#datasetBatchQuality')) $('#datasetBatchQuality').value = 'keep';
  if ($('#datasetBatchMarked')) $('#datasetBatchMarked').value = 'keep';
  if ($('#datasetBatchAddTags')) $('#datasetBatchAddTags').value = '';
  if ($('#datasetBatchRemoveTags')) $('#datasetBatchRemoveTags').value = '';
  if ($('#datasetBatchEditError')) $('#datasetBatchEditError').textContent = '';
  dialog.showModal();
}

export async function saveDatasetBatchEdit(event) {
  event?.preventDefault?.();
  if (!batchEditTargets.length) return;
  const dialog = $('#datasetBatchEditDialog');
  const errorBox = $('#datasetBatchEditError');
  const submitBtn = $('#saveDatasetBatchEdit');
  if (errorBox) errorBox.textContent = '';

  const updates = {};
  const taskMode = $('#datasetBatchTaskMode')?.value || 'keep';
  if (taskMode === 'set') updates.task = String($('#datasetBatchTaskValue')?.value || '').trim();
  else if (taskMode === 'clear') updates.task = '';

  const robotMode = $('#datasetBatchRobotMode')?.value || 'keep';
  if (robotMode === 'set') updates.robot_label = String($('#datasetBatchRobotValue')?.value || '').trim();
  else if (robotMode === 'clear') updates.robot_label = '';

  const qualityVal = $('#datasetBatchQuality')?.value;
  if (qualityVal !== undefined && qualityVal !== 'keep') updates.quality = qualityVal;

  const markedVal = $('#datasetBatchMarked')?.value;
  if (markedVal === 'true') updates.marked = true;
  else if (markedVal === 'false') updates.marked = false;

  const addTags = parseTagList($('#datasetBatchAddTags')?.value);
  if (addTags.length) updates.add_tags = addTags;
  const removeTags = parseTagList($('#datasetBatchRemoveTags')?.value);
  if (removeTags.length) updates.remove_tags = removeTags;

  if (!Object.keys(updates).length) {
    if (errorBox) errorBox.textContent = '请至少选择一项需要修改的内容';
    return;
  }

  if (submitBtn) submitBtn.disabled = true;
  try {
    const res = await api('/api/recordings/batch-metadata', {
      method: 'POST',
      body: JSON.stringify({ filenames: batchEditTargets, updates }),
    });
    const okCount = res.updated?.length || 0;
    const failCount = res.failed?.length || 0;
    dialog?.close?.();
    toast(`已批量更新 ${okCount} 个数据集${failCount ? `，失败 ${failCount} 个` : ''}`, failCount > 0 && okCount === 0);
    await loadDatasets();
  } catch (error) {
    if (errorBox) errorBox.textContent = error.message;
    toast(`批量修改失败：${error.message}`, true);
  } finally {
    if (submitBtn) submitBtn.disabled = false;
  }
}

export function renderDatasetTable(preservedSelected = null) {
  const body = $('#datasetRows');
  const summary = $('#datasetsSummary');
  if (!body) return;

  const selected = preservedSelected instanceof Set
    ? preservedSelected
    : new Set($$('#datasetRows input[type=checkbox]:checked').map(check => check.dataset.filename));

  const allFiles = datasetsData.files || [];
  const filteredActive = hasActiveDatasetFilters();
  const files = filterAndSortDatasets(allFiles, datasetFilters);

  syncDatasetFilterControls();
  body.textContent = '';

  if (summary) {
    const totalCount = datasetsData.total_count ?? allFiles.length;
    const totalSize = datasetsData.total_size_human || '0 B';
    if (filteredActive) {
      const filteredBytes = files.reduce((acc, item) => acc + (Number(item.size_bytes) || 0), 0);
      summary.textContent = `${datasetFormatLabels[datasetFormat]} 显示 ${files.length} / ${totalCount} 个（已筛选 · ${datasetDownloadBytes(filteredBytes)}） · 总大小 ${totalSize} · 存储目录: ${datasetsData.directory || ''}`;
    } else {
      summary.textContent = `${datasetFormatLabels[datasetFormat]} 共 ${totalCount} 个 · 总大小 ${totalSize} · 存储目录: ${datasetsData.directory || ''} · 提示: 可鼠标拖动框选（Alt 批量取消，Shift 连选）`;
    }
  }
  if ($('#selectAllDatasets')) $('#selectAllDatasets').checked = false;

  if (!allFiles.length) {
    const row = document.createElement('tr');
    const cell = document.createElement('td');
    cell.colSpan = 10;
    cell.style.textAlign = 'center';
    cell.style.color = 'var(--muted)';
    cell.style.padding = '24px 0';
    cell.textContent = '暂无录制数据集文件。可在“话题录制”页面点击“开始录制”生成 MCAP 或 LeRobot 数据集。';
    row.append(cell);
    body.append(row);
    updateSelectedDatasetCount();
    return;
  }

  if (!files.length) {
    const row = document.createElement('tr');
    const cell = document.createElement('td');
    cell.colSpan = 10;
    cell.style.textAlign = 'center';
    cell.style.color = 'var(--muted)';
    cell.style.padding = '24px 0';
    const msg = document.createElement('span');
    msg.textContent = '没有符合当前搜索或筛选条件的数据集。';
    const resetBtn = document.createElement('button');
    resetBtn.type = 'button';
    resetBtn.className = 'btn-sm';
    resetBtn.style.marginLeft = '10px';
    resetBtn.textContent = '重置筛选';
    resetBtn.onclick = resetDatasetFilters;
    cell.append(msg, resetBtn);
    row.append(cell);
    body.append(row);
    updateSelectedDatasetCount();
    return;
  }

  for (const file of files) {
    const row = document.createElement('tr');

    const selectCell = document.createElement('td');
    const check = document.createElement('input');
    check.type = 'checkbox';
    check.dataset.filename = datasetIdentifier(file);
    check.dataset.sourceFormat = isLeRobotDataset(file) ? 'LEROBOT_V3' : file.format === 'CAPTURE_BUNDLE' ? 'CAPTURE_BUNDLE' : 'MCAP';
    check.dataset.displayName = file.filename;
    check.dataset.uploadIdentity = file.platform_recording?.source_recording_id || file.platform_recording?.recording_id || datasetIdentifier(file);
    check.dataset.convertible = String(!isLeRobotDataset(file) && file.format !== 'CAPTURE_BUNDLE' && String(file.filename).endsWith('.mcap'));
    check.disabled = datasetUnavailable(file);
    check.checked = !check.disabled && selected.has(datasetIdentifier(file));
    check.onchange = updateSelectedDatasetCount;
    selectCell.append(check);

    const nameCell = document.createElement('td');
    const nameLine = document.createElement('div');
    nameLine.className = 'dataset-name-line';

    const starBtn = document.createElement('button');
    starBtn.type = 'button';
    starBtn.className = `dataset-star-btn${file.marked ? ' active' : ''}`;
    starBtn.textContent = file.marked ? '★' : '☆';
    starBtn.title = datasetUnavailable(file) ? '数据生成完成后可标记' : file.marked ? '取消星标' : '设为星标';
    starBtn.setAttribute('aria-label', file.marked ? `取消星标 ${file.filename}` : `星标 ${file.filename}`);
    starBtn.disabled = datasetUnavailable(file);
    starBtn.onclick = (e) => {
      e?.stopPropagation?.();
      return toggleDatasetMark(file);
    };

    const nameCode = document.createElement('code');
    nameCode.textContent = file.filename;
    nameCode.title = '双击可复制文件名';
    nameCode.style.cursor = 'pointer';
    nameCode.ondblclick = (e) => {
      e.stopPropagation();
      if (navigator.clipboard?.writeText) {
        navigator.clipboard.writeText(file.filename);
        toast(`已复制文件名：${file.filename}`);
      }
    };
    const formatTag = document.createElement('span');
    formatTag.className = 'tag';
    formatTag.style.cssText = 'font-size:11px;';
    formatTag.textContent = datasetFormatBadge(file);
    const daggerTag = createDaggerBadge(file);
    nameLine.append(starBtn, nameCode, formatTag);
    if (daggerTag) nameLine.append(daggerTag);
    nameCell.append(nameLine);

    const tags = Array.isArray(file.tags) ? file.tags : [];
    if (file.task || tags.length || file.notes) {
      const metaLine = document.createElement('div');
      metaLine.className = 'dataset-meta-line';
      if (file.task) {
        const taskPill = document.createElement('span');
        taskPill.className = 'dataset-task-pill';
        taskPill.textContent = `任务：${file.task}`;
        taskPill.title = file.task;
        metaLine.append(taskPill);
      }
      for (const tag of tags) {
        const chip = document.createElement('button');
        chip.type = 'button';
        chip.className = `dataset-tag-chip${datasetFilters.tag === tag ? ' active' : ''}`;
        chip.textContent = tag;
        chip.title = datasetFilters.tag === tag ? '点击取消按此标签筛选' : `点击按标签“${tag}”筛选`;
        chip.onclick = (e) => {
          e?.stopPropagation?.();
          datasetFilters.tag = datasetFilters.tag === tag ? '' : tag;
          renderDatasetTable();
        };
        metaLine.append(chip);
      }
      if (file.notes) {
        const noteSpan = document.createElement('span');
        noteSpan.className = 'dataset-note-preview';
        noteSpan.textContent = `📝 ${file.notes}`;
        noteSpan.title = file.notes;
        metaLine.append(noteSpan);
      }
      nameCell.append(metaLine);
    }

    const profileCell = document.createElement('td');
    const profileTag = document.createElement('span');
    profileTag.className = 'tag';
    profileTag.textContent = file.profile_display_name || file.profile_id || (file.inspection_pending ? '分析中…' : '未知（旧数据）');
    profileTag.title = file.robot_label
      ? `自定义名称: ${file.robot_label}${file.profile_id ? ` · 原始 Profile: ${file.profile_id}` : ''}`
      : file.profile_id
        ? `Profile: ${file.profile_id}${file.robot_name ? ` · Robot: ${file.robot_name}` : ''}`
        : file.inspection_pending ? '后台正在读取 MCAP 元数据' : '该文件没有 HC Teleop Profile metadata';
    if (!file.profile_id && !file.robot_label) {
      profileTag.style.color = 'var(--muted)';
      profileTag.style.borderColor = 'var(--border)';
    }
    profileCell.append(profileTag);

    const sizeCell = document.createElement('td');
    sizeCell.style.font = '12px monospace';
    sizeCell.textContent = file.size_human;

    const durationCell = document.createElement('td');
    durationCell.style.font = '12px monospace';
    durationCell.textContent = file.inspection_pending ? '分析中…' : (file.duration_human || '--');

    const msgCountCell = document.createElement('td');
    msgCountCell.style.font = '12px monospace';
    msgCountCell.style.color = 'var(--cyan)';
    msgCountCell.textContent = isLeRobotDataset(file) ? `${Number(file.frames ?? file.total_frames ?? 0).toLocaleString()} 帧 · ${file.total_episodes || 0} episode` : file.message_count ? `${file.message_count.toLocaleString()} 条` : (file.is_current ? '录制中…' : file.inspection_pending ? '分析中…' : '--');

    const topicsCell = document.createElement('td');
    topicsCell.style.fontSize = '12px';
    if (isLeRobotDataset(file)) {
      topicsCell.textContent = `${file.camera_count || 0} 路相机 · ${file.fps || 0} FPS`;
    } else if (file.topic_count) {
      topicsCell.textContent = `${file.topic_count} 个话题 (${file.avg_rate_hz || 0} Hz)`;
    } else {
      topicsCell.textContent = file.is_current ? '录制中…' : file.inspection_pending ? '分析中…' : '--';
    }

    const timeCell = document.createElement('td');
    timeCell.style.fontSize = '12px';
    timeCell.textContent = formatDatasetCreatedAt(file);

    const statusCell = document.createElement('td');
    if (isLeRobotDataset(file) && datasetUnavailable(file)) {
      renderDatasetExportProgress(statusCell, file);
    } else {
      const statusWrap = document.createElement('div');
      statusWrap.className = 'dataset-status-cell';
      const primaryBadge = document.createElement('span');
      if (file.is_current) {
        primaryBadge.className = 'recording-badge active';
        primaryBadge.style.cssText = 'padding:2px 6px;font-size:10px;';
        primaryBadge.innerHTML = `<i></i>${file.marked ? '已标记 · ' : ''}正在写入`;
      } else if (file.marked) {
        primaryBadge.className = 'tag';
        primaryBadge.style.cssText = 'border-color:#f5a344;color:#f5a344;';
        primaryBadge.textContent = '★ 已标记';
      } else {
        primaryBadge.className = 'tag';
        primaryBadge.style.cssText = 'border-color:#1c664b;color:#55d98b;';
        primaryBadge.textContent = '就绪';
      }
      statusWrap.append(primaryBadge);
      if (file.quality && DATASET_QUALITY_LABELS[file.quality]) {
        const qualityBadge = document.createElement('span');
        qualityBadge.className = `dataset-quality-tag quality-${file.quality}`;
        qualityBadge.textContent = DATASET_QUALITY_LABELS[file.quality];
        statusWrap.append(qualityBadge);
      }
      statusCell.append(statusWrap);
    }

    const actionCell = document.createElement('td');
    actionCell.style.textAlign = 'right';
    const group = document.createElement('div');
    group.className = 'btn-group';

    if (!datasetUnavailable(file) && (isLeRobotDataset(file) || file.details_available || file.channels?.length || file.message_count)) {
      if (!isLeRobotDataset(file) && file.format !== 'CAPTURE_BUNDLE') {
        const replayBtn = document.createElement('button');
        replayBtn.className = 'primary btn-sm';
        replayBtn.textContent = '重放';
        replayBtn.onclick = async () => {
          try { openStartReplayDialog(await fetchDatasetDetails(file)); }
          catch (error) { toast(`读取 MCAP 详情失败：${error.message}`, true); }
        };
        group.append(replayBtn);
      }

      const detailBtn = document.createElement('button');
      detailBtn.className = 'btn-sm';
      detailBtn.textContent = '详情';
      detailBtn.onclick = async () => {
        try { showDatasetDetails(await fetchDatasetDetails(file)); }
        catch (error) { toast(`读取数据集详情失败：${error.message}`, true); }
      };
      group.append(detailBtn);
    }

    const editBtn = document.createElement('button');
    editBtn.className = 'btn-sm';
    editBtn.textContent = '编辑';
    editBtn.disabled = datasetUnavailable(file);
    editBtn.title = datasetUnavailable(file) ? '数据生成完成后可编辑' : '修改文件名、任务、标签、质量与备注';
    editBtn.onclick = () => openDatasetEditDialog(file);

    const downloadLink = document.createElement(datasetUnavailable(file) ? 'button' : 'a');
    downloadLink.className = 'btn-sm';
    if (datasetUnavailable(file)) {
      downloadLink.disabled = true;
      downloadLink.title = '数据集生成完成后可下载';
    } else {
      downloadLink.href = `/api/recordings/${encodeURIComponent(datasetIdentifier(file))}/download?with_tags=1`;
      downloadLink.setAttribute('download', '');
      downloadLink.onclick = event => {
        event.preventDefault();
        return startDatasetDownload([datasetIdentifier(file)], true);
      };
    }
    downloadLink.textContent = '下载';

    const deleteBtn = document.createElement('button');
    deleteBtn.className = 'danger btn-sm';
    deleteBtn.textContent = '删除';
    deleteBtn.disabled = datasetUnavailable(file);
    deleteBtn.onclick = async () => {
      if (datasetUnavailable(file)) return;
      if (!confirm(`确认删除数据集 “${file.filename}”${isLeRobotDataset(file) ? ' 及其全部视频和数据' : ''}？`)) return;
      try {
        await api(`/api/recordings/${encodeURIComponent(datasetIdentifier(file))}`, { method: 'DELETE' });
        toast(`已删除数据集：${file.filename}`);
        await loadDatasets();
      } catch (err) {
        toast(`删除失败：${err.message}`, true);
      }
    };

    const uploadBtn = document.createElement('button');
    uploadBtn.className = 'btn-sm';
    uploadBtn.textContent = '上传';
    uploadBtn.disabled = datasetUnavailable(file);
    uploadBtn.title = datasetUnavailable(file) ? '数据生成完成后可上传' : '选择云存储或网盘目标上传';
    uploadBtn.onclick = () => {
      const item = {
        id: datasetIdentifier(file),
        name: file.filename,
        format: isLeRobotDataset(file) ? 'LeRobot' : file.format === 'CAPTURE_BUNDLE' ? 'CAPTURE_BUNDLE' : 'MCAP',
      };
      if (typeof window !== 'undefined' && window.storageUploadDatasets) {
        return window.storageUploadDatasets([item]);
      }
      return window.platformUploadHistory?.(item.id, item.name, item.format);
    };
    group.append(editBtn, downloadLink, uploadBtn, deleteBtn);
    actionCell.append(group);

    row.append(selectCell, nameCell, profileCell, sizeCell, durationCell, msgCountCell, topicsCell, timeCell, statusCell, actionCell);
    body.append(row);
  }
  updateSelectedDatasetCount();
}

export async function loadDatasets() {
  const body = $('#datasetRows');
  const summary = $('#datasetsSummary');
  if (!body || datasetLoading) return;
  datasetLoading = true;
  try {
    datasetsData = await api(`/api/recordings?format=${encodeURIComponent(datasetFormat)}&compact=1`);
    renderDatasetFormatTabs(datasetsData.format_counts);
    syncDatasetFilterOptions(datasetsData.files || []);
    renderDatasetTable();
  } catch (error) {
    if (summary) summary.textContent = `读取数据集列表失败: ${error.message}`;
    toast(`加载数据集失败：${error.message}`, true);
  } finally {
    datasetLoading = false;
    scheduleDatasetPolling(datasetsData.files || [], Boolean(summary?.textContent?.startsWith('读取数据集列表失败')));
  }
}

export function showDatasetDetails(file) {
  const dialog = $('#datasetDetailDialog');
  if (!dialog) return;
  currentDetailDataset = file;
  $('#datasetDetailTitle').textContent = file.filename;
  const profileLabel = file.profile_display_name || file.profile_id || '未知（旧数据）';
  $('#datasetDetailMeta').textContent = `机器人: ${profileLabel} · Profile: ${file.profile_id || '--'} · 生成时间: ${formatDatasetCreatedAt(file)} · 文件格式: ${file.format || 'MCAP'}`;

  const summary = $('#datasetDetailSummary');
  summary.textContent = '';
  const values = datasetSummaryValues(file);
  for (const [label, val] of values) {
    const span = document.createElement('span');
    const small = document.createElement('small'); small.textContent = label;
    const b = document.createElement('b'); b.textContent = val;
    span.append(small, b);
    summary.append(span);
  }

  const annotations = $('#datasetDetailAnnotations');
  if (annotations) {
    annotations.textContent = '';
    const tags = Array.isArray(file.tags) ? file.tags : [];
    const hasMeta = Boolean(file.marked || file.quality || tags.length || file.notes || file.meta_updated_at);
    annotations.hidden = !hasMeta;
    if (hasMeta) {
      if (file.marked || file.quality || file.meta_updated_at) {
        const row = document.createElement('div');
        row.className = 'dataset-detail-annotations-row';
        const lbl = document.createElement('span');
        lbl.className = 'dataset-detail-annotations-label';
        lbl.textContent = '标记';
        row.append(lbl);
        if (file.marked) {
          const star = document.createElement('span');
          star.className = 'tag';
          star.style.cssText = 'border-color:#f5a344;color:#f5a344;';
          star.textContent = '★ 已星标';
          row.append(star);
        }
        if (file.quality && DATASET_QUALITY_LABELS[file.quality]) {
          const q = document.createElement('span');
          q.className = `dataset-quality-tag quality-${file.quality}`;
          q.textContent = `质量：${DATASET_QUALITY_LABELS[file.quality]}`;
          row.append(q);
        }
        if (file.meta_updated_at) {
          const ts = document.createElement('span');
          ts.style.cssText = 'color:var(--muted);margin-left:auto;font-size:11px;';
          ts.textContent = `信息更新于 ${file.meta_updated_at}`;
          row.append(ts);
        }
        annotations.append(row);
      }
      if (tags.length) {
        const row = document.createElement('div');
        row.className = 'dataset-detail-annotations-row';
        const lbl = document.createElement('span');
        lbl.className = 'dataset-detail-annotations-label';
        lbl.textContent = '标签';
        row.append(lbl);
        for (const tag of tags) {
          const chip = document.createElement('span');
          chip.className = 'dataset-tag-chip';
          chip.textContent = tag;
          row.append(chip);
        }
        annotations.append(row);
      }
      if (file.notes) {
        const row = document.createElement('div');
        row.className = 'dataset-detail-annotations-row';
        row.style.alignItems = 'flex-start';
        const lbl = document.createElement('span');
        lbl.className = 'dataset-detail-annotations-label';
        lbl.textContent = '备注';
        const notesEl = document.createElement('p');
        notesEl.className = 'dataset-detail-notes';
        notesEl.textContent = file.notes;
        row.append(lbl, notesEl);
        annotations.append(row);
      }
    }
  }

  const detailEditBtn = $('#datasetDetailEditBtn');
  if (detailEditBtn) {
    detailEditBtn.disabled = datasetUnavailable(file);
    detailEditBtn.onclick = () => {
      dialog.close?.();
      openDatasetEditDialog(file);
    };
  }

  const tbody = $('#datasetDetailChannelRows');
  tbody.textContent = '';
  const channels = file.channels || [];
  if (!channels.length) {
    const tr = document.createElement('tr');
    const td = document.createElement('td');
    td.colSpan = 4;
    td.style.textAlign = 'center';
    td.style.color = 'var(--muted)';
    td.textContent = '暂无话题分布详情（文件可能为空或正在录制中）';
    tr.append(td);
    tbody.append(tr);
  } else {
    for (const ch of channels) {
      const tr = document.createElement('tr');
      const tdTopic = document.createElement('td');
      const code = document.createElement('code');
      code.textContent = ch.topic;
      tdTopic.append(code);
      const tdType = document.createElement('td');
      tdType.textContent = ch.type;
      const tdCount = document.createElement('td');
      tdCount.style.font = '12px monospace';
      tdCount.textContent = `${(ch.count || 0).toLocaleString()} ${isLeRobotDataset(file) ? '帧' : '条'}`;
      const tdRate = document.createElement('td');
      tdRate.className = 'topic-rate ok';
      tdRate.textContent = `${Number(ch.rate_hz || 0).toFixed(1)} Hz`;
      tr.append(tdTopic, tdType, tdCount, tdRate);
      tbody.append(tr);
    }
  }

  renderDatasetVideos(file);
  dialog.showModal();
}

export function openStartReplayDialog(file) {
  if (isLeRobotDataset(file)) return;
  const dialog = $('#startReplayDialog');
  if (!dialog) return;
  $('#startReplayFilename').value = file.filename;
  const profileLabel = file.profile_display_name || file.profile_id || '未知（旧数据）';
  $('#startReplayMeta').textContent = `数据集：${file.filename} · 机器人：${profileLabel} · 时长 ${file.duration_human || '--'} · ${(file.message_count || 0).toLocaleString()} 条消息`;
  dialog.showModal();
}
