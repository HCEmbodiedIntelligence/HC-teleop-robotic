import { $, datasetFormat } from './state.js';
import { api } from './api.js';

export const DATASET_QUALITY_LABELS = {good: '合格', review: '待复查', discard: '废弃'};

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
