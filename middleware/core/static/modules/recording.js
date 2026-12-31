import {
  $,
  STANDARD_ROS_TYPES,
  closeSafeDialog,
  config,
  discoveredTopics,
  latestTopicHealth,
  openSafeDialog,
  profilesData,
  recordTopicRename,
  setDiscoveredTopics,
} from './state.js';
import { api, toast } from './api.js';
import { renderCameraTopicOptions } from './camera.js';
import { renderStandardTopics } from './config.js';
import { isLeRobotDataset } from './dataset_info.js';

export function updateRecordingFormatFields() {
  const format=$('#topicRecordingFormat')?.value;
  const usesLeRobot=['lerobot','both'].includes(format);
  const help = {
    mcap: '本地保存 MCAP，RGB/深度保留在所选话题中。实际上传什么，在“上传管理 → 上传格式”选择。',
    mcap_mp4: '本地整理为 MCAP＋独立 RGB MP4＋无损 16-bit 深度 MKV (FFV1)＋时间戳清单。上传该原始包时，在上传管理中选择同名格式。',
    lerobot: '本地保存 LeRobot v3 目录：RGB MP4、Parquet 和元数据。上传格式在上传管理中单独选择。',
    both: '本地同时保存 MCAP 和 LeRobot。上传其中一份还是两份，在上传管理中选择；双份上传要求平台方案同时支持 MCAP 和 LeRobot。'
  };
  if ($('#recordingFormatHelp')) $('#recordingFormatHelp').textContent=(help[format] || '') + ' 保存配置后对下一段录制生效。';
  for(const id of ['#topicRecordingLerobotFps','#topicRecordingLerobotTask']) {
    if($(id)) $(id).disabled=!usesLeRobot;
  }
  if (typeof window !== 'undefined') window.platformSyncLocalFormat?.(format);
}
if (typeof window !== 'undefined') {
  window.getLocalRecordingFormat = () => $('#topicRecordingFormat')?.value || 'both';
}

export function exportProgressText(progress={}) {
  const percent = Math.max(0, Math.min(100, Number(progress.percent) || 0));
  const cur = Number(progress.current);
  const tot = Number(progress.total);
  let count = '';
  if (Number.isFinite(cur) && tot > 0) {
    if (progress.unit === 'B' && tot >= 1024 * 1024) {
      const mb = 1024 * 1024;
      count = ` · ${(cur / mb).toFixed(1)} / ${(tot / mb).toFixed(1)} MB`;
    } else {
      count = ` · ${cur.toLocaleString()} / ${tot.toLocaleString()} ${progress.unit || ''}`;
    }
  }
  return `${progress.stage || '正在生成'} · ${percent.toFixed(0)}%${count}`;
}

export function datasetUnavailable(file) {
  return Boolean(file.is_current) || ((isLeRobotDataset(file) || file.format === 'CAPTURE_BUNDLE') && ['pending','queued','running','exporting','paused','draining','error','failed'].includes(file.export_state));
}

export function renderDatasetExportProgress(cell, file) {
  const progress = file.export_progress || {};
  const failed = ['error','failed'].includes(file.export_state) || progress.state === 'error';
  const box = document.createElement('div');
  box.className = `dataset-export-progress${failed ? ' failed' : ''}`;
  const label = document.createElement('span');
  label.textContent = failed ? `导出失败：${file.export_error || progress.error || '请检查录制状态'}` : exportProgressText(progress);
  box.append(label);
  if (!failed) {
    const bar = document.createElement('progress');
    bar.max = 100;
    bar.value = Math.max(0, Math.min(100, Number(progress.percent) || 0));
    bar.setAttribute('aria-label', progress.stage || (file.format === 'CAPTURE_BUNDLE' ? '视频打包进度' : 'LeRobot 导出进度'));
    box.append(bar);
  }
  cell.append(box);
}

export function recordingExportSummary(status={}) {
  const state=status.export_progress?.state || status.export_state;
  const error=status.export_progress?.state ? status.export_progress.error : status.export_error;
  const prefix = status.format === 'mcap_mp4' ? '视频打包' : 'LeRobot';
  if(error) return `${prefix} 导出失败：${error}`;
  if(!state || state==='idle' || state==='disabled') return '';
  const labels={pending:'等待生成',queued:'等待生成',running:'正在生成',exporting:'正在生成',paused:'已暂停（录制优先）',completed:'已生成',complete:'已生成',done:'已生成',failed:'导出失败',error:'导出失败'};
  const progress = status.export_progress ? ` · ${exportProgressText(status.export_progress)}` : '';
  return `${prefix} ${labels[state] || state}${progress}${status.lerobot_path ? ` · ${status.lerobot_path}` : ''}`;
}

export function renderRecordingExport(status) {
  const element=$('#recordingExportStatus');
  if(!element) return;
  const text=recordingExportSummary(status);
  element.textContent=text;
  element.hidden=!text;
  const state=status.export_progress?.state || status.export_state;
  const error=status.export_progress?.state ? status.export_progress.error : status.export_error;
  element.className=error || ['failed','error'].includes(state) ? 'dialog-error' : 'muted';
}

export function standardTopicSet() {
  return new Set(Object.values(profilesData.standard_topics||{}));
}

export function customRecordingRules() {
  const standard = standardTopicSet();
  return (config?.ros?.subscriptions||[]).filter(item=>(item.outputs||[]).includes('record') && !standard.has(item.topic));
}

export function setTopicRecording(topic,type,enabled,maxHz=0,description=undefined) {
  const subscriptions=config.ros.subscriptions||(config.ros.subscriptions=[]);
  let item=subscriptions.find(value=>value.topic===topic);
  if(enabled) {
    if(!item) {
      item={enabled:true,topic,type,max_hz:Number(maxHz)||0,outputs:[]};
      subscriptions.push(item);
    }
    if(description!==undefined)item.description=description;
    item.type=type||item.type;
    item.enabled=true;
    item.max_hz=Number(maxHz)||0;
    if(!item.outputs.includes('record'))item.outputs.push('record');
  } else if(item) {
    item.outputs=(item.outputs||[]).filter(output=>output!=='record');
    if(!item.outputs.length)subscriptions.splice(subscriptions.indexOf(item),1);
    if(Array.isArray(config?.camera?.streams)) {
      for(const stream of config.camera.streams) {
        if(!stream)continue;
        if(stream.topic===topic||stream.custom_topic===topic) {
          stream.enabled=false;
        }
      }
    }
  }
  renderRecordingRules();
  renderStandardTopics();
  renderCameraTopicOptions();
}

export function renderTopicHealthBadge(topic, defaultMinHz = 10, defaultTargetHz = 50) {
  const info = latestTopicHealth[topic];
  const hz = Number(info?.hz || 0);
  const minHz = Number(info?.min_hz || defaultMinHz || 10);
  const targetHz = Number(info?.target_hz || defaultTargetHz || 50);
  const hasData = Boolean(info?.has_data);
  const state = info?.state || (!hasData ? 'no_data' : (minHz > 0 && hz < minHz ? 'low_rate' : 'ok'));

  let badgeClass = 'status-none';
  let badgeText = '无消息 (0 Hz)';
  let hzClass = 'none';

  if (state === 'ok') {
    badgeClass = 'status-ok';
    badgeText = `达标 (${hz.toFixed(1)} Hz)`;
    hzClass = 'ok';
  } else if (state === 'low_rate') {
    badgeClass = 'status-low';
    badgeText = `偏低 (${hz.toFixed(1)} Hz)`;
    hzClass = 'low';
  }

  const rateCell = document.createElement('td');
  const rateSpan = document.createElement('span');
  rateSpan.className = `topic-rate ${hzClass}`;
  rateSpan.textContent = hasData ? `${hz.toFixed(1)} Hz` : '0.0 Hz';
  rateCell.append(rateSpan);

  const stdCell = document.createElement('td');
  const stdSpan = document.createElement('span');
  stdSpan.className = 'topic-target-rate';
  stdSpan.textContent = minHz > 0 ? `≥ ${minHz.toFixed(0)} Hz (${targetHz.toFixed(0)} Hz)` : '--';
  stdCell.append(stdSpan);

  const statusCell = document.createElement('td');
  const badgeSpan = document.createElement('span');
  badgeSpan.className = `topic-status-badge ${badgeClass}`;
  const dot = document.createElement('i');
  badgeSpan.append(dot, document.createTextNode(badgeText));
  statusCell.append(badgeSpan);

  return { rateCell, stdCell, statusCell };
}

export function updateReadinessBanner(data = {}) {
  const banner = $('#recordingReadinessBanner');
  const text = $('#recordingReadinessText');
  if (!banner || !text || !config) return;

  const check = data.recording_readiness;
  if (check) {
    const names = {hands: '双手', left_hand: '左手', right_hand: '右手', left_wrist: '左腕相机', right_wrist: '右腕相机', head: '头部相机'};
    const simulated = Object.entries(check.sensor_sources || {})
      .filter(([, source]) => source === 'simulated')
      .map(([name]) => names[name] || name);
    const notice = simulated.length ? `${simulated.join('、')}为模拟数据，仅限本机保存。` : '';
    const waiting = check.waiting_for_actions?.length || 0;
    banner.className = 'recording-readiness-banner ' + (check.ready ? 'ready' : 'warn');
    if (!check.ready) {
      text.textContent = '⚠️ ' + notice + (check.reason || '等待读取进程就绪');
    } else if (waiting) {
      text.textContent = `🟢 ${notice}当前输出锁定，${check.topic_count - waiting} 路观测就绪，${waiting} 路动作等待输出。可在本机录制观测。`;
    } else {
      text.textContent = `🟢 ${notice}已选的 ${check.topic_count} 路录制话题全部就绪。`;
    }
    return;
  }

  const recordingSubs = (config.ros?.subscriptions || []).filter(
    item => item.enabled !== false && (item.outputs || []).includes('record')
  );

  if (!recordingSubs.length) {
    banner.className = 'recording-readiness-banner warn';
    text.textContent = '⚠️ 当前未勾选任何需要录制的话题，请在下方勾选内置或自定义话题';
    return;
  }

  let noDataCount = 0;
  let lowRateCount = 0;
  let okCount = 0;

  for (const item of recordingSubs) {
    const info = latestTopicHealth[item.topic];
    if (!info || info.state === 'no_data') {
      noDataCount++;
    } else if (info.state === 'low_rate') {
      lowRateCount++;
    } else {
      okCount++;
    }
  }

  if (noDataCount === 0 && lowRateCount === 0) {
    banner.className = 'recording-readiness-banner ready';
    text.textContent = `🟢 录制检测就绪：已勾选的 ${recordingSubs.length} 个话题全部正常接收且频率达标`;
  } else {
    banner.className = 'recording-readiness-banner warn';
    const problems = [];
    if (noDataCount > 0) problems.push(`${noDataCount} 个无数据`);
    if (lowRateCount > 0) problems.push(`${lowRateCount} 个频率不足`);
    text.textContent = `⚠️ 待录制话题检测未达标：${problems.join('，')}（共勾选 ${recordingSubs.length} 个话题，已就绪 ${okCount} 个）`;
  }
}

export let editingRecordingItem=null;

export function openRecordingEditor(item=null) {
  editingRecordingItem=item;
  $('#recordingEditTitle').textContent=item?'修改自定义消息':'添加自定义消息';
  $('#recordTopic').value=item?.topic||'';
  $('#recordDescription').value=item?.description||'';
  $('#recordMaxHz').value=item?String(item.max_hz||0):'';
  renderRecordTypeOptions(item?.type||'');
  if(!item)$('#recordType').value='';
  $('#recordingEditError').textContent='';
  openSafeDialog($('#recordingEditDialog'));
}

export function saveRecordingEditor(event) {
  event.preventDefault();
  const topic=$('#recordTopic').value.trim(), type=$('#recordType').value;
  const maxHz=Number($('#recordMaxHz').value), description=$('#recordDescription').value.trim();
  const fail=message=>{$('#recordingEditError').textContent=message;};
  if(!topic.startsWith('/')||/\s/.test(topic))return fail('消息名称必须以 / 开头，不能包含空格');
  if(!type)return fail('请选择消息类型');
  if(!Number.isFinite(maxHz)||maxHz<0)return fail('限频必须是非负数');
  const subscriptions=config.ros.subscriptions||(config.ros.subscriptions=[]);
  if(subscriptions.some(item=>item!==editingRecordingItem&&item.topic===topic))return fail('该消息已存在，请修改已有条目');
  if(editingRecordingItem) {
    const oldTopic=editingRecordingItem.topic;
    const streams=config.camera?.streams||[];
    if(streams.some(stream=>(stream.custom_topic||stream.topic)===oldTopic)&&
       !['sensor_msgs/msg/Image','sensor_msgs/msg/CompressedImage'].includes(type))
      return fail('该话题用于相机投射，消息类型必须是图像');
    Object.assign(editingRecordingItem,{topic,type,max_hz:maxHz,description});
    if(oldTopic && oldTopic!==topic)recordTopicRename(oldTopic,topic);
    for(const stream of streams) {
      if(stream.topic===oldTopic)stream.topic=topic;
      if(stream.custom_topic===oldTopic)stream.custom_topic=topic;
    }
    // Preserve pending camera choices when refreshing the topic selector.
    document.querySelectorAll('[data-camera-select]').forEach(select=>{
      if(select.value===oldTopic)select.options[select.selectedIndex].value=topic;
    });
    renderRecordingRules(); renderStandardTopics(); renderCameraTopicOptions();
  } else setTopicRecording(topic,type,true,maxHz,description);
  closeSafeDialog($('#recordingEditDialog'));
  toast('已更新；点击“保存录制配置”写入文件');
}

export function renderRecordingRules() {
  const body=$('#recordingRows');
  if(!body||!config)return;
  body.textContent='';
  for(const item of customRecordingRules()) {
    const row=document.createElement('tr');
    const enabledCell=document.createElement('td'), enabled=document.createElement('input');
    enabled.type='checkbox'; enabled.checked=item.enabled!==false;
    enabled.onchange=()=>{item.enabled=enabled.checked;};
    enabledCell.append(enabled);
    const topic=document.createElement('td'), topicCode=document.createElement('code');
    topicCode.textContent=item.topic; topicCode.title=item.topic; topic.append(topicCode);
    const descriptionCell=document.createElement('td');
    descriptionCell.textContent=item.description||'—';
    const type=document.createElement('td'); type.textContent=item.type;

    const { rateCell, stdCell } = renderTopicHealthBadge(item.topic, Number(item.min_hz)||5, Number(item.target_hz)||10);

    const rateCellInput=document.createElement('td'); rateCellInput.textContent=item.max_hz||0;
    const action=document.createElement('td'), edit=document.createElement('button'), remove=document.createElement('button');
    edit.textContent='修改'; edit.onclick=()=>openRecordingEditor(item);
    remove.className='remove'; remove.textContent='删除';
    remove.onclick=()=>setTopicRecording(item.topic,item.type,false);
    const actions=document.createElement('div'); actions.className='recording-row-actions';
    edit.type=remove.type='button'; actions.append(edit,remove); action.append(actions); row.append(enabledCell,topic,descriptionCell,type,rateCell,stdCell,rateCellInput,action); body.append(row);
  }
  if(!body.children.length) {
    const row=document.createElement('tr'), cell=document.createElement('td');
    cell.colSpan=8; cell.textContent='暂无自定义录制消息，可从下方添加。'; row.append(cell); body.append(row);
  }
}


export function renderRecordTypeOptions(selectedType=undefined) {
  const select=$('#recordType');
  if(!select)return;
  const current=selectedType===undefined?(select.value||''):selectedType;
  const types=new Set(STANDARD_ROS_TYPES);
  if(current)types.add(current);
  for(const item of discoveredTopics) {
    for(const type of item.types||[])types.add(type);
  }
  select.textContent='';
  const placeholder=document.createElement('option');
  placeholder.value=''; placeholder.textContent='请选择消息类型';
  select.append(placeholder);
  for(const type of [...types].sort()) {
    const option=document.createElement('option');
    option.value=type;
    option.textContent=type;
    select.append(option);
  }
  select.value=types.has(current)?current:'';
}

export async function loadTopics() {
  try {
    setDiscoveredTopics(await api('/api/ros/topics'));
    renderCameraTopicOptions();
    const topicOptions=$('#rosTopicOptions');
    topicOptions.textContent='';
    for(const item of discoveredTopics) {
      const option=document.createElement('option');
      option.value=item.topic;
      topicOptions.append(option);
    }
    renderRecordTypeOptions();
    toast(discoveredTopics.length?`发现 ${discoveredTopics.length} 个 ROS 2 话题`:'未发现 ROS 2 话题');
  } catch(error) { toast(error.message,true); }
}
