import { $ } from './state.js';
import { DATASET_QUALITY_LABELS } from './dataset_info.js';
import { datasetUnavailable } from './recording.js';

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
      if (s === 'active' && !(file.is_current || ['pending', 'queued', 'running', 'exporting', 'paused', 'draining'].includes(file.export_state))) return false;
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
