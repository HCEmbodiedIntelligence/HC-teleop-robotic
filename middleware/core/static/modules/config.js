import {
  $,
  $$,
  cloneConfig,
  closeSafeDialog,
  config,
  configActionInFlight,
  getPath,
  openSafeDialog,
  pendingTopicRenames,
  persistedConfig,
  profilesData,
  setPath,
  setProfilesData,
  simulationLastState,
  standardTopicStandards,
  standardTopicTypes,
} from './state.js';
import { api, toast } from './api.js';
import { isControlBusy } from './telemetry.js';
import { collectCameraStreams, renderCameraCompatibilityHint, renderCameraStreams } from './camera.js';
import {
  renderRecordingRules,
  renderTopicHealthBadge,
  setTopicRecording,
  updateRecordingFormatFields,
} from './recording.js';

export function renderConfig() {
  $$('[data-path]').forEach(input=>{
    const value=getPath(config,input.dataset.path);
    if(input.type==='checkbox') input.checked=Boolean(value);
    else input.value=value??'';
    if (input.dataset?.path === 'ros.command_mux.source') {
      delete input.dataset.dirty;
      if (!input.dataset.dirtyBound && typeof input.addEventListener === 'function') {
        input.dataset.dirtyBound = '1';
        input.addEventListener('change', () => {
          if (input.dataset) input.dataset.dirty = '1';
        });
      }
    }
  });
  if($('#topicRecordingDirectory')) {
    $('#topicRecordingDirectory').value = config?.ros?.recording?.directory || 'runtime/topic_recordings';
  }
  const recordingConfig=config?.ros?.recording || {};
  if($('#topicRecordingFormat')) $('#topicRecordingFormat').value=recordingConfig.format || 'mcap';
  if($('#topicRecordingLerobotFps')) $('#topicRecordingLerobotFps').value=recordingConfig.lerobot_fps ?? 15;
  if($('#topicRecordingLerobotTask')) $('#topicRecordingLerobotTask').value=recordingConfig.lerobot_task || '遥操作';
  updateRecordingFormatFields();
  renderCameraStreams();
  renderCameraCompatibilityHint();
  renderRecordingRules();
  renderStandardTopics();
  renderConfigInterface();
  renderRuntimeDomain(simulationLastState);
}


function describeConfigInput(input) {
  const label = typeof input?.closest === 'function' ? input.closest('label') : null;
  const firstNode = label?.childNodes?.[0];
  const labelText = String(firstNode?.textContent || '').trim();
  return labelText || String(input?.dataset?.path || '配置项');
}

function readDataPathInputs(draft, inputs) {
  for (const input of inputs) {
    let value = input.type === 'checkbox' ? input.checked : input.value;
    if (input.type === 'number') {
      const raw = String(input.value ?? '').trim();
      if (raw === '') {
        throw new Error(`数值配置项“${describeConfigInput(input)}”不能为空`);
      }
      value = Number(raw);
      if (!Number.isFinite(value)) {
        throw new Error(`数值配置项“${describeConfigInput(input)}”格式无效`);
      }
    }
    setPath(draft, input.dataset.path, value);
  }
}

function readRecordingFields(draft) {
  if($('#topicRecordingDirectory')) {
    if(!draft.ros) draft.ros = {};
    if(!draft.ros.recording) draft.ros.recording = {};
    draft.ros.recording.directory = $('#topicRecordingDirectory').value.trim() || 'runtime/topic_recordings';
    if($('#topicRecordingFormat')) draft.ros.recording.format=$('#topicRecordingFormat').value;
    if($('#topicRecordingLerobotFps')) {
      const fps=Number($('#topicRecordingLerobotFps').value);
      if(!Number.isInteger(fps) || fps<1 || fps>60) throw new Error('LeRobot 帧率需为 1–60 的整数');
      draft.ros.recording.lerobot_fps=fps;
    }
    if($('#topicRecordingLerobotTask')) draft.ros.recording.lerobot_task=$('#topicRecordingLerobotTask').value.trim() || '遥操作';
  }
}

export function collectConfig(scope = 'all') {
  const normalizedScope = String(scope || 'all').trim().toLowerCase();
  if (normalizedScope === 'config') {
    const draft = cloneConfig(persistedConfig || config || {}) || {};
    const configRoot = $('#config');
    const inputs = configRoot
      ? $$('[data-path]', configRoot)
      : $$('[data-path]').filter(el => !String(el?.dataset?.path || '').startsWith('camera.'));
    readDataPathInputs(draft, inputs);
    return draft;
  }
  if (normalizedScope === 'cameras') {
    const draft = cloneConfig(persistedConfig || config || {}) || {};
    const camInputs = $$('[data-path]').filter(el => String(el?.dataset?.path || '').startsWith('camera.'));
    readDataPathInputs(draft, camInputs);
    collectCameraStreams(draft);
    const enabledCamTopics = new Set(
      (Array.isArray(draft.camera?.streams) ? draft.camera.streams : [])
        .filter(stream => stream?.enabled && stream?.topic)
        .map(stream => String(stream.topic))
    );
    const renameCamTopics = new Set(enabledCamTopics);
    for (const s of [
      ...(Array.isArray(config?.camera?.streams) ? config.camera.streams : []),
      ...(Array.isArray(persistedConfig?.camera?.streams) ? persistedConfig.camera.streams : []),
    ]) {
      if (s?.enabled && s?.topic) renameCamTopics.add(String(s.topic));
    }
    const liveSubs = Array.isArray(config?.ros?.subscriptions) ? config.ros.subscriptions : [];
    if (liveSubs.length && renameCamTopics.size) {
      if (!draft.ros || typeof draft.ros !== 'object') draft.ros = {};
      if (!Array.isArray(draft.ros.subscriptions)) draft.ros.subscriptions = [];
      for (const [oldTopic, newTopic] of pendingTopicRenames.entries()) {
        if (!renameCamTopics.has(newTopic) && !renameCamTopics.has(oldTopic)) continue;
        const oldStillLive = liveSubs.some(item => item?.topic === oldTopic);
        const liveMatch = liveSubs.find(item => item?.topic === newTopic);
        if (!oldStillLive && liveMatch) {
          const oldIdx = draft.ros.subscriptions.findIndex(item => item?.topic === oldTopic);
          const hasNew = draft.ros.subscriptions.some(item => item?.topic === newTopic);
          if (oldIdx >= 0) {
            if (hasNew) draft.ros.subscriptions.splice(oldIdx, 1);
            else draft.ros.subscriptions[oldIdx] = cloneConfig(liveMatch);
          }
        }
      }
      for (const topic of enabledCamTopics) {
        if (!draft.ros.subscriptions.some(item => item?.topic === topic)) {
          const match = liveSubs.find(item => item?.topic === topic);
          if (match) draft.ros.subscriptions.push(cloneConfig(match));
        }
      }
    }
    return draft;
  }
  if (normalizedScope === 'recording') {
    const draft = cloneConfig(persistedConfig || config || {}) || {};
    if (Array.isArray(config?.ros?.subscriptions)) {
      if (!draft.ros || typeof draft.ros !== 'object') draft.ros = {};
      draft.ros.subscriptions = cloneConfig(config.ros.subscriptions);
    }
    if (Array.isArray(config?.camera?.streams)) {
      if (!draft.camera || typeof draft.camera !== 'object') draft.camera = {};
      draft.camera.streams = cloneConfig(config.camera.streams);
    }
    readRecordingFields(draft);
    return draft;
  }
  const draft = cloneConfig(config || {}) || {};
  readDataPathInputs(draft, $$('[data-path]'));
  readRecordingFields(draft);
  collectCameraStreams(draft);
  return draft;
}

export function renderStandardTopics() {
  const labels={
    vr_frame:'VR Frame', joint_state:'关节反馈', joint_target:'控制器关节目标', joint_command:'机器人关节命令',
    ee_target:'控制器末端目标', ee_visual_target:'可视化末端目标', ee_actual:'实际末端位姿',
    solver_state:'求解器状态', base_move:'底盘运动',
  };
  const body=$('#standardTopicRows');
  if(!body)return;
  body.textContent='';
  for(const [key,topic] of Object.entries(profilesData.standard_topics||{})) {
    const type=standardTopicTypes[key]||'std_msgs/msg/String';
    const std = standardTopicStandards[key] || { target_hz: 50, min_hz: 20 };
    const row=document.createElement('tr');
    const recordCell=document.createElement('td'), record=document.createElement('input');
    record.type='checkbox';
    record.checked=(config?.ros?.subscriptions||[]).some(item=>item.topic===topic&&item.enabled!==false&&(item.outputs||[]).includes('record'));
    record.onchange=()=>setTopicRecording(topic,type,record.checked);
    recordCell.append(record);
    const purpose=document.createElement('td');
    purpose.textContent=labels[key]||key;
    const value=document.createElement('td'), code=document.createElement('code');
    code.textContent=topic; code.title=topic;
    value.append(code);
    const typeCell=document.createElement('td');
    typeCell.textContent=type;

    const { rateCell, stdCell, statusCell } = renderTopicHealthBadge(topic, std.min_hz, std.target_hz);
    row.append(recordCell,purpose,value,typeCell,rateCell,stdCell,statusCell);
    body.append(row);
  }
}

export function renderConfigInterface() {
  const labels={
    vr_frame:'VR Frame', joint_state:'关节反馈', joint_target:'控制器关节目标', joint_command:'机器人关节命令',
    ee_target:'控制器末端目标', ee_visual_target:'可视化末端目标', ee_actual:'实际末端位姿',
    solver_state:'求解器状态', base_move:'底盘运动',
  };
  const body=$('#configInterfaceRows');
  if(!body)return;
  body.textContent='';
  for(const [key,topic] of Object.entries(profilesData.standard_topics||{})) {
    const row=document.createElement('tr');
    const purpose=document.createElement('td');
    purpose.textContent=labels[key]||key;
    const value=document.createElement('td'), code=document.createElement('code');
    code.textContent=topic; code.title=topic;
    value.append(code);
    const typeCell=document.createElement('td');
    typeCell.textContent=standardTopicTypes[key]||'std_msgs/msg/String';
    row.append(purpose,value,typeCell);
    body.append(row);
  }
}

export function renderProfileDetail() {
  const select=$('#robotProfileSelect');
  const profile=profilesData.profiles.find(item=>item.id===select.value);
  const detail=$('#profileDetail');
  detail.textContent='';
  const busy = configActionInFlight || (typeof isControlBusy === 'function' && isControlBusy());
  if ($('#activateProfile')) $('#activateProfile').disabled = busy || !profile || profile.schema === 'invalid';
  if ($('#deleteProfile')) $('#deleteProfile').disabled = busy || !profile;
  $('#activeProfileBadge').textContent=profilesData.active?`当前：${profilesData.active}`:'未选择';
  if(!profile) {
    detail.textContent='暂无可用机器人配置，请先导入 URDF 和 YAML。';
    return;
  }
  const title=document.createElement('strong');
  title.textContent=profile.display_name||profile.id;
  const id=document.createElement('code');
  id.textContent=profile.id;
  const summary=document.createElement('div');
  summary.className='profile-summary';
  const values=[
    ['格式',profile.schema||'--'],
    ['URDF',profile.urdf||'--'],
    ['关节',profile.joint_count??'--'],
    ['自由关节',profile.free_joint_count??'--'],
    ['任务',profile.task_count??'--'],
    ['机械臂',profile.arm_count??'--'],
  ];
  for(const [label,value] of values) {
    const cell=document.createElement('span');
    const small=document.createElement('small'); small.textContent=label;
    const text=document.createElement('b'); text.textContent=String(value);
    cell.append(small,text); summary.append(cell);
  }
  const heading=document.createElement('div');
  heading.className='profile-heading';
  heading.append(title,id);
  detail.append(heading,summary);
  for(const warning of profile.warnings||[]) {
    const message=document.createElement('p');
    message.className='profile-warning';
    message.textContent=warning;
    detail.append(message);
  }
}

export function renderProfiles(preselect='') {
  const select=$('#robotProfileSelect');
  const desired=preselect||select.value||profilesData.active;
  select.textContent='';
  for(const profile of profilesData.profiles) {
    const option=document.createElement('option');
    option.value=profile.id;
    option.textContent=`${profile.display_name||profile.id}${profile.id===profilesData.active?'（当前）':''}`;
    option.disabled=profile.schema==='invalid';
    select.append(option);
  }
  if(profilesData.profiles.some(profile=>profile.id===desired))select.value=desired;
  renderStandardTopics();
  renderConfigInterface();
  renderProfileDetail();
}

export async function loadProfiles(preselect='') {
  try {
    setProfilesData(await api('/api/robot-profiles'));
    profilesData.standard_topics={vr_frame:config?.vr?.data_topic||'/vrdata',...profilesData.standard_topics};
    renderProfiles(preselect);
  } catch(error) {
    toast(`机器人配置加载失败：${error.message}`,true);
  }
}


export function configureProfileDialog() {
  const dialog=$('#importProfileDialog');
  const form=$('#importProfileForm');
  const errorBox=$('#importProfileError');
  const clearError=()=>{
    if(errorBox){
      errorBox.textContent='';
      errorBox.classList.add('hidden');
    }
  };
  const close=()=>{
    clearError();
    closeSafeDialog(dialog);
  };
  $('#openImportProfile').onclick=()=>{
    clearError();
    openSafeDialog(dialog);
  };
  $('#closeImportProfile').onclick=close;
  $('#cancelImportProfile').onclick=close;
  form.onsubmit=async event=>{
    event.preventDefault();
    clearError();
    const button=$('#submitImportProfile');
    button.disabled=true;
    button.textContent='正在校验…';
    try {
      const result=await api('/api/robot-profiles/import',{method:'POST',body:new FormData(form)});
      form.reset();
      close();
      await loadProfiles(result.profile.id);
      toast(`已导入 ${result.profile.display_name||result.profile.id}`);
    } catch(error) {
      let msg = error.message;
      if (msg.includes('already exists')) {
        const id = msg.replace('robot profile already exists:', '').trim();
        msg = `导入失败：配置 ID “${id}” 已存在。若需重新导入，请先在主界面点击“删除配置”删除旧配置，或在上方填写不同的“配置 ID”。`;
      } else {
        msg = `导入失败：${msg}`;
      }
      if(errorBox){
        errorBox.textContent=msg;
        errorBox.classList.remove('hidden');
      }
      toast(msg,true);
    } finally {
      button.disabled=false;
      button.textContent='校验并导入';
    }
  };
}


export function renderRuntimeDomain(value) {
  const field=$('#runtimeRosDomain'), hint=$('#runtimeRosDomainHint');
  if(!field||!hint)return;
  const actual=value?.ros_domain_id;
  field.value=Number.isInteger(actual)?String(actual):'—';
  if(!Number.isInteger(actual)) {hint.textContent='尚未取得运行时域，请检查服务连接';return;}
  const configured=config?.ros?.domain_id;
  if(value.runtime_mode==='teleop') {
    hint.textContent=`真机遥操实际使用域 ${actual}`+(Number.isInteger(configured)&&configured!==actual?`；启动参数覆盖了保存的默认域 ${configured}`:'');
  } else {
    hint.textContent=`隔离仿真实际使用域 ${actual}；启动指定的真机域 ${value.hardware_domain_id??'—'} 不用于仿真`;
  }
}
