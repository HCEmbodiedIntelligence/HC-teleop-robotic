import {
  $,
  $$,
  DEFAULT_TOPIC_DESCRIPTIONS,
  beginControlMutation,
  clearPendingTopicRenames,
  cloneConfig,
  closeSafeDialog,
  config,
  configActionInFlight,
  controlMutationPending,
  datasetFormat,
  discoveredTopics,
  endControlMutation,
  getPath,
  latestRecordingActive,
  latestRecordingActiveSig,
  openSafeConfirmDialog,
  openSafeDialog,
  pendingTopicRenames,
  persistedConfig,
  profilesData,
  setConfig,
  setConfigActionInFlight,
  setControlMutationPending,
  setDatasetFormat,
  setPersistedConfig,
  setProfilesData,
  setText,
  syncControlSourceState,
  titles,
  updateUploadPanel,
  ws,
} from './state.js';
import {
  api,
  configAction,
  ensureAuthenticated,
  notifyConfigApplied,
  toast,
} from './api.js';
import {
  bindInterventionControls,
  connectWebSocket,
  getSafetyGuardSnapshot,
  hasSafetyGuardChanged,
  isControlBusy,
  isPageVisible,
  refreshStatus,
  renderSafetyButton,
  renderStatus,
  safetyOutputEnabled,
  syncControlBusyUi,
  syncSafetyFreshness,
  toggleSafety,
  updateStatusPolling,
} from './telemetry.js';
import { renderCameraCompatibilityHint, renderCameraStreams, renderCameraTopicOptions } from './camera.js';
import {
  loadTopics,
  openRecordingEditor,
  renderRecordTypeOptions,
  renderRecordingRules,
  saveRecordingEditor,
  updateRecordingFormatFields,
} from './recording.js';
import {
  collectConfig,
  configureProfileDialog,
  loadProfiles,
  renderConfig,
  renderConfigInterface,
  renderProfileDetail,
  renderProfiles,
  renderStandardTopics,
} from './config.js';
import {
  addDatasetEditTags,
  datasetFilters,
  datasetFormatLabels,
  datasetsData,
  initDatasetMarqueeSelection,
  loadDatasets,
  openDatasetBatchEditDialog,
  renderDatasetFormatTabs,
  renderDatasetTable,
  resetDatasetFilters,
  restoreDatasetDownloadJobs,
  saveDatasetBatchEdit,
  saveDatasetEdit,
  startDatasetDownload,
  updateDatasetPolling,
  updateSelectedDatasetCount,
} from './datasets.js';
import { bindSimulationControls, loadSimulation } from './simulation.js';

export function route() {
  const requested = location.hash.slice(1) || 'overview';
  const page = titles[requested] ? requested : 'overview';
  $$('.page').forEach(el => el.classList.toggle('hidden', el.id !== page));
  $$('nav a').forEach(el => el.classList.toggle('active', el.dataset.page === page));
  $('#pageTitle').textContent = titles[page];
  if (page === 'topics') loadTopics();
  updateDatasetPolling(page);
  updateUploadPanel(page);
  if (page === 'config') loadProfiles($('#robotProfileSelect')?.value);
  if (page === 'logs') window.TeleopDiagnosticLogs?.panel?.refresh();
}


export function renderPrecheckWarningDialog(precheck, onForceStart) {
  const dialog = $('#precheckWarningDialog');
  if (!dialog) return false;
  const issues = Array.isArray(precheck?.issues) ? precheck.issues : [];
  const hasDiskLow = issues.some(
    iss => iss?.kind === 'disk_low' || iss?.state === 'disk_low',
  );
  const canForce = precheck?.can_force !== false && !hasDiskLow;
  if ($('#precheckWarningSummary')) {
    $('#precheckWarningSummary').textContent = precheck?.reason
      || `检测到 ${issues.length} 个待录制话题未检测到消息或频率未达标：`;
  }
  const tbody = $('#precheckIssueRows');
  if (tbody) {
    tbody.textContent = '';
    for (const iss of issues) {
      const isDiskLow = iss?.kind === 'disk_low' || iss?.state === 'disk_low';
      const isClockSkew = iss?.kind === 'clock_skew' || iss?.state === 'clock_skew';
      const isDepthMissing = iss?.kind === 'depth_missing';
      const tr = document.createElement('tr');
      const tdTopic = document.createElement('td');
      const code = document.createElement('code');
      code.textContent = isDiskLow ? '磁盘空间 (Storage)' : (iss?.topic || '--');
      tdTopic.append(code);
      const tdHz = document.createElement('td');
      tdHz.className = 'topic-rate ' + (!isDiskLow && !isClockSkew && iss?.hz > 0 ? 'low' : 'none');
      if (isDiskLow) {
        const freeGb = precheck?.storage?.free_gb;
        tdHz.textContent = freeGb != null ? `剩余 ${Number(freeGb).toFixed(2)} GB` : '--';
      } else if (isClockSkew) {
        tdHz.textContent = iss?.skew_ms != null
          ? `偏移 ${Math.round(Number(iss.skew_ms))} ms`
          : `${Number(iss?.hz || 0).toFixed(1)} Hz`;
      } else {
        tdHz.textContent = `${Number(iss?.hz || 0).toFixed(1)} Hz`;
      }
      const tdStd = document.createElement('td');
      tdStd.className = 'topic-target-rate';
      if (isDiskLow) {
        const minGb = precheck?.storage?.thresholds?.block_start_free_gb;
        tdStd.textContent = minGb != null ? `≥ ${Number(minGb).toFixed(1)} GB` : '需清理空间';
      } else if (isClockSkew) {
        tdStd.textContent = '墙钟同步';
      } else {
        tdStd.textContent = `≥ ${Number(iss?.min_hz || 0).toFixed(0)} Hz`;
      }
      const tdDiag = document.createElement('td');
      const badge = document.createElement('span');
      badge.className = 'topic-status-badge ' + (!isDiskLow && !isClockSkew && !isDepthMissing && iss?.hz > 0 ? 'status-low' : 'status-none');
      if (isDiskLow) {
        badge.textContent = iss?.reason || '磁盘可用空间不足';
      } else if (isClockSkew) {
        badge.textContent = iss?.reason || '时钟域异常';
      } else if (isDepthMissing) {
        badge.textContent = iss?.reason || '必选深度流缺失';
      } else {
        badge.textContent = iss?.state === 'no_data' ? '未检测到消息' : '频率偏低';
      }
      tdDiag.append(badge);
      tr.append(tdTopic, tdHz, tdStd, tdDiag);
      tbody.append(tr);
    }
  }
  const forceBtn = $('#confirmForceStartBtn');
  if (forceBtn) {
    forceBtn.hidden = !canForce;
    forceBtn.disabled = !canForce;
    forceBtn.onclick = async () => {
      if (!canForce) return;
      closeSafeDialog(dialog);
      if (typeof onForceStart === 'function') await onForceStart();
    };
  }
  openSafeDialog(dialog);
  return true;
}

export async function init() {
  if ($('#stopButton')) {
    $('#stopButton').onclick = toggleSafety;
    renderSafetyButton({});
  }
  restoreDatasetDownloadJobs();
  bindInterventionControls();
  route();
  bindSimulationControls();
  window.addEventListener('hashchange',route);
  try {
    if (typeof fetch === 'function') {
      const authResp = await fetch('/api/auth/status', { credentials: 'same-origin' });
      if (authResp?.ok) {
        const authState = await authResp.json();
        if (authState?.auth_required && !authState?.authenticated) {
          await ensureAuthenticated();
        }
      }
    }
  } catch (_) {}
  loadSimulation({ background: true });
  setInterval(()=>{if(isPageVisible())loadSimulation({ background: true });},2000);
  try {
    const loadedCfg = await api('/api/config');
    for(const item of loadedCfg?.ros?.subscriptions||[]) {
      if(!item.description&&DEFAULT_TOPIC_DESCRIPTIONS[item.topic])item.description=DEFAULT_TOPIC_DESCRIPTIONS[item.topic];
    }
    setPersistedConfig(loadedCfg);
    setConfig(cloneConfig(loadedCfg));
    renderConfig();
    renderRecordTypeOptions();
    setText('#cameraConfigError','');
  } catch(error){setText('#cameraConfigError',`相机配置加载失败：${error.message}。请刷新页面重试。`);toast(error.message,true);}
  try {setProfilesData(await api('/api/robot-profiles'));renderProfiles();renderStandardTopics();renderRecordingRules();}
  catch(error){toast(error.message,true);}
  if (!ws || ws.readyState >= 2) {
    connectWebSocket();
  }
  updateStatusPolling({ immediate: true });
  $('#refreshTopics').onclick=loadTopics;
  $('#recordTopic').onchange=()=>{
    const match=discoveredTopics.find(item=>item.topic===$('#recordTopic').value.trim());
    if(match?.types?.length)renderRecordTypeOptions(match.types[0]);
  };
  $('#addRecording').onclick=()=>openRecordingEditor();
  $('#closeRecordingEdit').onclick=$('#cancelRecordingEdit').onclick=()=>closeSafeDialog($('#recordingEditDialog'));
  $('#recordingEditForm').onsubmit=saveRecordingEditor;
  $('#refreshProfiles').onclick=()=>loadProfiles($('#robotProfileSelect').value);
  $('#robotProfileSelect').onchange=renderProfileDetail;
  $('#deleteProfile').onclick=async()=>{
    if (configActionInFlight || isControlBusy()) return;
    const profileId=$('#robotProfileSelect').value;
    if(!profileId)return;
    const profile=profilesData.profiles.find(p=>p.id===profileId);
    const name=profile?.display_name||profileId;
    const isActive=profileId===profilesData.active;
    const msg=isActive
      ?`确认删除当前活动机器人配置 “${name}” (${profileId}) 及其全部模型和配置文件？\n注意：删除后当前活动配置将被清空。`
      :`确认删除机器人配置 “${name}” (${profileId}) 及其全部模型和配置文件？`;
    const confirmed = await openSafeConfirmDialog(msg, {
      title: '确认删除机器人配置',
      confirmLabel: '确认删除',
      danger: true,
    });
    if (!confirmed) return;
    if (configActionInFlight || isControlBusy()) return;
    setConfigActionInFlight(true);
    beginControlMutation();
    syncControlBusyUi();
    try {
      const result=await api(`/api/robot-profiles/${encodeURIComponent(profileId)}`,{method:'DELETE'});
      if(result.cleared_active){
        profilesData.active='';
        if(config?.robot_profiles)config.robot_profiles.active='';
        if(persistedConfig?.robot_profiles)persistedConfig.robot_profiles.active='';
      }
      toast(`已删除机器人配置：${name}`);
      await loadProfiles();
    } catch(error){toast(`删除失败：${error.message}`,true);}
    finally {
      setConfigActionInFlight(false);
      endControlMutation();
      syncControlBusyUi();
    }
  };
  $('#activateProfile').onclick=()=>configAction(async()=>{
    const profileId=$('#robotProfileSelect').value;
    if(!profileId)return;
    try {
      const result=await api(`/api/robot-profiles/${encodeURIComponent(profileId)}/activate`,{method:'POST'});
      profilesData.active=result.active;
      setPersistedConfig(result.config);
      setConfig(cloneConfig(result.config));
      renderConfig();
      await loadProfiles(result.active);
      notifyConfigApplied(result,'机器人配置已保存');
    } catch(error){
      if (error?.payload?.config && typeof error.payload.config === 'object') {
        if (error.payload.active) profilesData.active = error.payload.active;
        setPersistedConfig(error.payload.config);
        setConfig(cloneConfig(error.payload.config));
        renderConfig();
        await loadProfiles(profilesData.active).catch(()=>{});
      }
      toast(`应用失败：${error.message}`,true);
    }
  });
  const snapshotConfigState=()=>config?cloneConfig(config):null;
  const captureDirtyCameraDom=(baseCfg)=>{
    const selects=new Map();
    const codecs=new Map();
    const baseStreams=Array.isArray(baseCfg?.camera?.streams)?baseCfg.camera.streams:[];
    $$('[data-camera-select]').forEach((sel, idx)=>{
      const key=String(sel?.dataset?.cameraSelect||'');
      const curVal=String(sel?.value??'');
      const baseStream=baseStreams.find(s=>String(s?.id||'')===key)||baseStreams[idx];
      const baseVal=baseStream?.enabled===false?'':String(baseStream?.topic||'');
      if(key && curVal!==baseVal) selects.set(key, curVal);
    });
    $$('[data-camera-codec]').forEach((sel, idx)=>{
      const key=String(sel?.dataset?.cameraCodec||'');
      const curVal=String(sel?.value??'');
      const baseStream=baseStreams.find(s=>String(s?.id||'')===key)||baseStreams[idx];
      const baseVal=String(baseStream?.codec||baseCfg?.camera?.codec||'H264');
      if(key && curVal && curVal!==baseVal) codecs.set(key, curVal);
    });
    const inputs=new Map();
    $$('[data-path]').forEach(inp=>{
      const p=String(inp?.dataset?.path||'');
      if(!p.startsWith('camera.'))return;
      const cur=inp.type==='checkbox'?Boolean(inp.checked):String(inp.value??'');
      const baseRaw=getPath(baseCfg, p);
      const base=inp.type==='checkbox'?Boolean(baseRaw):String(baseRaw??'');
      if(cur!==base) inputs.set(p, cur);
    });
    return {selects, codecs, inputs};
  };
  const restoreDirtyCameraDom=(snap)=>{
    if(!snap)return;
    let changed=false;
    $$('[data-camera-select]').forEach(sel=>{
      const key=String(sel?.dataset?.cameraSelect||'');
      if(!snap.selects.has(key))return;
      const wanted=snap.selects.get(key);
      const hasOpt=Array.from(sel.options||[]).some(o=>o.value===wanted);
      if(hasOpt && sel.value!==wanted){
        sel.value=wanted;
        changed=true;
      }
    });
    $$('[data-camera-codec]').forEach(sel=>{
      const key=String(sel?.dataset?.cameraCodec||'');
      if(!snap.codecs?.has(key))return;
      const wanted=snap.codecs.get(key);
      const hasOpt=Array.from(sel.options||[]).some(o=>o.value===wanted);
      if(hasOpt && sel.value!==wanted){
        sel.value=wanted;
        changed=true;
      }
    });
    $$('[data-path]').forEach(inp=>{
      const p=String(inp?.dataset?.path||'');
      if(!snap.inputs.has(p))return;
      const wanted=snap.inputs.get(p);
      if(inp.type==='checkbox') inp.checked=Boolean(wanted);
      else inp.value=String(wanted);
      changed=true;
    });
    if(changed) renderCameraCompatibilityHint();
  };
  const applySavedConfig=(nextCfg, scope='all', dirtyCameraDom=null)=>{
    if (scope === 'config' && config && typeof config === 'object') {
      setPersistedConfig(nextCfg, { preserveTopicRenames: true });
      const merged = cloneConfig(nextCfg);
      if (config.camera !== undefined) merged.camera = cloneConfig(config.camera);
      if (config.ros && typeof config.ros === 'object') {
        if (!merged.ros || typeof merged.ros !== 'object') merged.ros = {};
        if (config.ros.recording !== undefined) merged.ros.recording = cloneConfig(config.ros.recording);
        if (Array.isArray(config.ros.subscriptions)) merged.ros.subscriptions = cloneConfig(config.ros.subscriptions);
      }
      setConfig(merged);
      const configRoot = $('#config');
      const cfgInputs = configRoot
        ? $$('[data-path]', configRoot)
        : $$('[data-path]').filter(el => !String(el?.dataset?.path || '').startsWith('camera.'));
      for (const input of cfgInputs) {
        const val = getPath(merged, input.dataset.path);
        if (input.type === 'checkbox') input.checked = Boolean(val);
        else input.value = val ?? '';
        if (input.dataset) delete input.dataset.dirty;
      }
      renderConfigInterface();
      return;
    }
    if (scope === 'cameras' && config && typeof config === 'object') {
      setPersistedConfig(nextCfg, { preserveTopicRenames: true });
      const merged = cloneConfig(config);
      merged.camera = cloneConfig(nextCfg?.camera || {});
      const enabledCamTopics = new Set(
        (Array.isArray(nextCfg?.camera?.streams) ? nextCfg.camera.streams : [])
          .filter(stream => stream?.enabled && stream?.topic)
          .map(stream => String(stream.topic))
      );
      for (const [oldTopic, newTopic] of [...pendingTopicRenames.entries()]) {
        if (enabledCamTopics.has(newTopic)) pendingTopicRenames.delete(oldTopic);
      }
      if (Array.isArray(nextCfg?.ros?.subscriptions) && enabledCamTopics.size) {
        if (!merged.ros || typeof merged.ros !== 'object') merged.ros = {};
        const curSubs = Array.isArray(merged.ros.subscriptions) ? merged.ros.subscriptions : [];
        for (const sub of nextCfg.ros.subscriptions) {
          if (sub?.topic && enabledCamTopics.has(sub.topic) && !curSubs.some(item => item?.topic === sub.topic)) {
            curSubs.push(cloneConfig(sub));
          }
        }
        merged.ros.subscriptions = curSubs;
      }
      setConfig(merged);
      $$('[data-path]').forEach(input => {
        if (!String(input?.dataset?.path || '').startsWith('camera.')) return;
        const val = getPath(merged, input.dataset.path);
        if (input.type === 'checkbox') input.checked = Boolean(val);
        else input.value = val ?? '';
      });
      renderCameraStreams();
      renderCameraCompatibilityHint();
      renderRecordingRules();
      renderStandardTopics();
      return;
    }
    setPersistedConfig(nextCfg);
    if (scope === 'recording' && config && typeof config === 'object') {
      const merged = cloneConfig(config);
      if (!merged.ros || typeof merged.ros !== 'object') merged.ros = {};
      merged.ros.recording = cloneConfig(nextCfg?.ros?.recording || {});
      merged.ros.subscriptions = cloneConfig(nextCfg?.ros?.subscriptions || []);
      merged.camera = cloneConfig(nextCfg?.camera || merged.camera || {});
      setConfig(merged);
      clearPendingTopicRenames();
      const recCfg = merged?.ros?.recording || {};
      if ($('#topicRecordingDirectory')) $('#topicRecordingDirectory').value = recCfg.directory || 'runtime/topic_recordings';
      if ($('#topicRecordingFormat')) $('#topicRecordingFormat').value = recCfg.format || 'mcap';
      if ($('#topicRecordingLerobotFps')) $('#topicRecordingLerobotFps').value = recCfg.lerobot_fps ?? 15;
      if ($('#topicRecordingLerobotTask')) $('#topicRecordingLerobotTask').value = recCfg.lerobot_task || '遥操作';
      updateRecordingFormatFields();
      renderRecordingRules();
      renderStandardTopics();
      renderCameraStreams();
      renderCameraCompatibilityHint();
      restoreDirtyCameraDom(dirtyCameraDom);
      return;
    }
    setConfig(cloneConfig(nextCfg));
    renderConfig();
  };
  const handleFailedConfigSave=(prevConfig,error,scope='all',dirtyCameraDom=null)=>{
    // 503 means the server already persisted payload.config on disk before control_runtime failed.
    if (error?.payload?.config && typeof error.payload.config === 'object') {
      applySavedConfig(error.payload.config, scope, dirtyCameraDom);
    } else {
      const rollbackCfg = persistedConfig ? cloneConfig(persistedConfig) : prevConfig;
      if (rollbackCfg) {
        if (scope === 'config' && prevConfig) {
          const merged = cloneConfig(rollbackCfg);
          if (prevConfig.camera !== undefined) merged.camera = cloneConfig(prevConfig.camera);
          if (prevConfig.ros && typeof prevConfig.ros === 'object') {
            if (!merged.ros || typeof merged.ros !== 'object') merged.ros = {};
            if (prevConfig.ros.recording !== undefined) merged.ros.recording = cloneConfig(prevConfig.ros.recording);
            if (Array.isArray(prevConfig.ros.subscriptions)) merged.ros.subscriptions = cloneConfig(prevConfig.ros.subscriptions);
          }
          setConfig(merged);
        } else if (scope === 'cameras' && prevConfig) {
          const merged = cloneConfig(prevConfig);
          merged.camera = cloneConfig(rollbackCfg.camera || {});
          setConfig(merged);
          renderCameraStreams();
          renderCameraCompatibilityHint();
        } else {
          clearPendingTopicRenames();
          setConfig(rollbackCfg);
          renderRecordingRules();
          renderStandardTopics();
          renderCameraStreams();
          renderCameraCompatibilityHint();
          if (scope === 'recording') {
            restoreDirtyCameraDom(dirtyCameraDom);
          }
        }
      }
    }
    toast(error.message,true);
  };
  $('#saveConfig').onclick=()=>configAction(async()=>{
    const prevConfig=snapshotConfigState();
    try {
      const result=await api('/api/config',{method:'PUT',body:JSON.stringify(collectConfig('config'))});
      applySavedConfig(result.config, 'config');
      notifyConfigApplied(result,'配置已保存');
    }catch(error){
      handleFailedConfigSave(prevConfig,error,'config');
    }
  });
  const resetSafetyBtn=$('#resetSafetyTuningDefaults');
  if(resetSafetyBtn)resetSafetyBtn.onclick=async()=>{
    if (configActionInFlight || isControlBusy()) return;
    try {
      const activeProfile=String(profilesData?.active||config?.robot_profiles?.active||'').trim();
      const selectedProfile=String($('#robotProfileSelect')?.value||'').trim();
      const targetProfile=activeProfile||selectedProfile;
      const defaultsUrl=targetProfile
        ?`/api/config/defaults?profile=${encodeURIComponent(targetProfile)}`
        :'/api/config/defaults';
      const resp=await api(defaultsUrl);
      const defaults=(resp?.defaults&&typeof resp.defaults==='object')?resp.defaults:{};
      const resolvedProfile=String(resp?.profile_id||targetProfile||'').trim();
      const safetyPanel=$('#safetyTuningPanel');
      for(const [path,value] of Object.entries(defaults)){
        if(path==='vr.web_pose_hz')continue;
        const input=safetyPanel
          ? safetyPanel.querySelector(`[data-path="${path}"]`)
          : document.querySelector(`[data-path="${path}"]`);
        if(!input)continue;
        if(input.type==='checkbox')input.checked=Boolean(value);
        else input.value=String(value);
        if(input.dataset)input.dataset.dirty='1';
      }
      const label=resolvedProfile?`机型 ${resolvedProfile} `:'';
      if(!activeProfile){
        toast(`已填入${label}默认安全与速率参数（尚未激活机型），请点击“保存并应用”生效`);
      }else{
        const mismatchHint=(selectedProfile&&selectedProfile!==activeProfile)
          ?`（下拉框所选 ${selectedProfile} 尚未应用，如需切换请先在上方应用机型）`
          :'';
        toast(`已填入当前生效${label}默认值，请点击“保存并应用”生效${mismatchHint}`);
      }
    } catch(error){
      toast(`读取默认配置失败：${error.message}`,true);
    }
  };
  $('#cameraStreamCards')?.addEventListener('change',renderCameraCompatibilityHint);
  $('[data-path="camera.fec.enabled"]')?.addEventListener('change',renderCameraCompatibilityHint);
  $('#saveCameras').onclick=()=>configAction(async()=>{
    const prevConfig=snapshotConfigState();
    try {
      const result=await api('/api/config',{method:'PUT',body:JSON.stringify(collectConfig('cameras'))});
      applySavedConfig(result.config, 'cameras');
      notifyConfigApplied(result,'四路相机话题绑定已保存');
    }catch(error){
      handleFailedConfigSave(prevConfig,error,'cameras');
    }
  });
  $('#saveRecording').onclick=()=>configAction(async()=>{
    const prevConfig=snapshotConfigState();
    const dirtyCameraDom=captureDirtyCameraDom(prevConfig||persistedConfig);
    try {
      const result=await api('/api/config',{method:'PUT',body:JSON.stringify(collectConfig('recording'))});
      applySavedConfig(result.config, 'recording', dirtyCameraDom);
      notifyConfigApplied(result,'录制配置已保存');
    }catch(error){
      handleFailedConfigSave(prevConfig,error,'recording',dirtyCameraDom);
    }
  });
  if($('#topicRecordingFormat')) $('#topicRecordingFormat').onchange=updateRecordingFormatFields;
  let pendingStop = null;
  let pendingStart = null;
  latestRecordingActiveSig.subscribe(() => {
    // A VR or another browser can stop a capture before its start reply arrives.
    if (!latestRecordingActive) pendingStart = null;
  });
  async function triggerStartRecording(force = false) {
    // Same-ID retries share one outcome. One lost response cannot invalidate
    // another in-flight attempt for the same capture.
    // A completed capture may have gone directly from idle to idle between
    // observations. Its outstanding responses still belong to the old ID.
    if (pendingStart?.observedIdle) pendingStart = null;
    let start = pendingStart ||= { inFlight: 0 };
    start.inFlight++;
    try {
      // An idle status can enable Start before the previous HTTP stop arrives.
      if (pendingStop?.requestId && !latestRecordingActive) {
        window.platformRecordingStopped?.(pendingStop.requestId);
      }
      pendingStop = null;
      let selection = typeof window !== 'undefined' && window.platformRecordingSelection
        ? await window.platformRecordingSelection()
        : { mode: 'local' };
      if (pendingStart !== start) return;
      if (selection?.request_id && start.id && selection.request_id !== start.id) {
        start.inFlight--;
        start = pendingStart = { inFlight: 1 };
      }
      if (selection?.mode === 'local' && !selection.request_id) {
        // LAN HTTP origins support getRandomValues even without randomUUID.
        start.id ||= Array.from(crypto.getRandomValues(new Uint8Array(16)),
          byte => byte.toString(16).padStart(2, '0')).join('');
        selection = { ...selection, request_id: start.id };
      }
      start.id = selection?.request_id;
      const result = await api('/api/recording/start', {
        method: 'POST',
        body: JSON.stringify({ force, selection }),
      });
      if (pendingStart !== start) return;
      if (result.replayed || result.recording === false) {
        // A closed request cannot become live again, even if its original
        // success arrives after this replay.
        pendingStart = null;
        if (selection?.request_id) window.platformRecordingStopped?.(selection.request_id);
        toast(`该请求对应的录制已结束（${result.path}），本次未启动新录制`);
      } else if (!start.confirmed) {
        start.confirmed = true;
        toast(`已开始话题录制：${result.path}`);
      }
      // A missing status is not evidence that the capture stopped.
      const snapshot = await refreshStatus({ background: true });
      if (pendingStart === start && snapshot?.recording?.recording === false && !latestRecordingActive) {
        start.observedIdle = true;
        if (start.id) window.platformRecordingStopped?.(start.id);
      }
    } catch (error) {
      if (pendingStart === start && !start.confirmed && start.inFlight === 1) {
        toast(`启动录制失败：${error.message}`, true);
      }
    } finally {
      start.inFlight--;
      if (pendingStart === start && start.inFlight === 0) pendingStart = null;
    }
  }

  if($('#startRecordingBtn')) {
    $('#startRecordingBtn').onclick=async()=>{
      try {
        const precheck = await api('/api/recording/precheck', { method: 'POST' });
        if (!precheck.ready) {
          if (!precheck.topic_count) {
            toast('尚未勾选任何需要录制的话题，请先在下方勾选待录制话题', true);
            return;
          }
          if (renderPrecheckWarningDialog(precheck, () => triggerStartRecording(true))) {
            return;
          }
        }
        await triggerStartRecording(false);
      } catch(error) {
        toast(`录制预检失败：${error.message}`, true);
      }
    };
  }
  if($('#stopRecordingBtn')) {
    $('#stopRecordingBtn').onclick=async()=>{
      pendingStart = null;
      const stop = { requestId: window.platformRecordingRequestId?.() };
      pendingStop = stop;
      try {
        const result=await api('/api/recording/stop',{method:'POST'});
        // A failed status refresh can leave the previous recording marked active.
        if (!result.superseded && pendingStop === stop) {
          window.platformRecordingStopped?.(stop.requestId);
        }
        await refreshStatus({ background: true });
        if (result.superseded || pendingStop !== stop || latestRecordingActive) {
          toast(`上一段录制已停止，共录制 ${result.status?.messages||0} 条消息`);
        } else {
          toast(`话题录制已停止，本次共录制 ${result.status?.messages||0} 条消息`);
        }
      } catch(error){toast(`停止录制失败：${error.message}`,true);}
      finally { if (pendingStop === stop) pendingStop = null; }
    };
  }
  if($('#refreshDatasets')) $('#refreshDatasets').onclick = loadDatasets;
  if($('#datasetSearchInput')) {
    $('#datasetSearchInput').oninput = () => {
      datasetFilters.query = $('#datasetSearchInput').value;
      renderDatasetTable();
    };
    $('#datasetSearchInput').onkeydown = (e) => {
      if (e.key === 'Escape' && datasetFilters.query) {
        datasetFilters.query = '';
        $('#datasetSearchInput').value = '';
        renderDatasetTable();
      }
    };
  }
  if($('#datasetFilterRobot')) {
    $('#datasetFilterRobot').onchange = () => {
      datasetFilters.robot = $('#datasetFilterRobot').value;
      renderDatasetTable();
    };
  }
  if($('#datasetFilterStatus')) {
    $('#datasetFilterStatus').onchange = () => {
      datasetFilters.status = $('#datasetFilterStatus').value;
      renderDatasetTable();
    };
  }
  if($('#datasetFilterTag')) {
    $('#datasetFilterTag').onchange = () => {
      datasetFilters.tag = $('#datasetFilterTag').value;
      renderDatasetTable();
    };
  }
  if($('#datasetFilterDuration')) {
    $('#datasetFilterDuration').onchange = () => {
      datasetFilters.duration = $('#datasetFilterDuration').value;
      renderDatasetTable();
    };
  }
  if($('#datasetFilterTime')) {
    $('#datasetFilterTime').onchange = () => {
      datasetFilters.time = $('#datasetFilterTime').value;
      if (datasetFilters.time !== 'custom') {
        datasetFilters.dateFrom = '';
        datasetFilters.dateTo = '';
      }
      renderDatasetTable();
    };
  }
  if($('#datasetFilterDateFrom')) {
    $('#datasetFilterDateFrom').onchange = () => {
      datasetFilters.dateFrom = $('#datasetFilterDateFrom').value;
      renderDatasetTable();
    };
  }
  if($('#datasetFilterDateTo')) {
    $('#datasetFilterDateTo').onchange = () => {
      datasetFilters.dateTo = $('#datasetFilterDateTo').value;
      renderDatasetTable();
    };
  }
  if($('#datasetSortSelect')) {
    $('#datasetSortSelect').onchange = () => {
      datasetFilters.sort = $('#datasetSortSelect').value || 'time_desc';
      renderDatasetTable();
    };
  }
  if($('#datasetFilterReset')) {
    $('#datasetFilterReset').onclick = resetDatasetFilters;
  }
  if($('#closeDatasetEdit')) $('#closeDatasetEdit').onclick = () => closeSafeDialog($('#datasetEditDialog'));
  if($('#cancelDatasetEdit')) $('#cancelDatasetEdit').onclick = () => closeSafeDialog($('#datasetEditDialog'));
  if($('#datasetEditAddTagBtn')) {
    $('#datasetEditAddTagBtn').onclick = () => addDatasetEditTags($('#datasetEditTagInput')?.value || '');
  }
  if($('#datasetEditTagInput')) {
    $('#datasetEditTagInput').onkeydown = (e) => {
      if (e.key === 'Enter' || e.key === ',' || e.key === '，') {
        e.preventDefault();
        addDatasetEditTags($('#datasetEditTagInput').value);
      }
    };
  }
  if($('#datasetEditForm')) $('#datasetEditForm').onsubmit = saveDatasetEdit;

  if($('#batchEditDatasets')) $('#batchEditDatasets').onclick = openDatasetBatchEditDialog;
  if($('#datasetBatchTaskMode')) {
    $('#datasetBatchTaskMode').onchange = () => {
      if ($('#datasetBatchTaskValue')) $('#datasetBatchTaskValue').hidden = $('#datasetBatchTaskMode').value !== 'set';
    };
  }
  if($('#datasetBatchRobotMode')) {
    $('#datasetBatchRobotMode').onchange = () => {
      if ($('#datasetBatchRobotValue')) $('#datasetBatchRobotValue').hidden = $('#datasetBatchRobotMode').value !== 'set';
    };
  }
  if($('#closeDatasetBatchEdit')) $('#closeDatasetBatchEdit').onclick = () => closeSafeDialog($('#datasetBatchEditDialog'));
  if($('#cancelDatasetBatchEdit')) $('#cancelDatasetBatchEdit').onclick = () => closeSafeDialog($('#datasetBatchEditDialog'));
  if($('#datasetBatchEditForm')) $('#datasetBatchEditForm').onsubmit = saveDatasetBatchEdit;

  $$('[data-dataset-format]').forEach(button => {
    button.onclick = async () => {
      const selected = button.dataset.datasetFormat;
      if (!datasetFormatLabels[selected] || selected === datasetFormat) return;
      setDatasetFormat(selected);
      renderDatasetFormatTabs(datasetsData.format_counts);
      if ($('#datasetsSummary')) $('#datasetsSummary').textContent = `正在加载 ${datasetFormatLabels[selected]} 数据集…`;
      await loadDatasets({ queueIfBusy: true });
    };
  });
  if($('#selectAllDatasets')) {
    $('#selectAllDatasets').onchange = () => {
      const checked = $('#selectAllDatasets').checked;
      $$('#datasetRows input[type=checkbox]:not(:disabled)').forEach(cb => {
        cb.checked = checked;
      });
      updateSelectedDatasetCount();
    };
  }
  initDatasetMarqueeSelection();

  if($('#batchDeleteDatasets')) {
    $('#batchDeleteDatasets').onclick = async () => {
      const selected = $$('#datasetRows input[type=checkbox]:checked')
        .map(cb => cb.dataset.filename)
        .filter(Boolean);
      if (!selected.length) return;
      const confirmed = await openSafeConfirmDialog(
        `确认批量删除选中的 ${selected.length} 个数据集文件？此操作不可恢复。`,
        { title: '确认批量删除数据集', confirmLabel: '确认删除', danger: true },
      );
      if (!confirmed) return;
      try {
        const res = await api('/api/recordings/batch-delete', {
          method: 'POST',
          body: JSON.stringify({ filenames: selected }),
        });
        toast(`已批量删除 ${res.deleted?.length || 0} 个数据集文件`);
        await loadDatasets();
      } catch (err) {
        toast(`批量删除失败：${err.message}`, true);
      }
    };
  }
  if($('#batchConvertLerobot')) {
    $('#batchConvertLerobot').onclick = async () => {
      const selected = $$('#datasetRows input[type=checkbox]:checked')
        .map(cb => cb.dataset.filename);
      if (!selected.length) return;
      try {
        const res = await api('/api/recordings/batch-convert-lerobot', {
          method: 'POST', body: JSON.stringify({ filenames: selected }),
        });
        const skipped = res.skipped?.length || 0;
        toast(`已加入 LeRobot 转换队列 ${res.accepted?.length || 0} 个${skipped ? `，跳过 ${skipped} 个` : ''}`);
        await loadDatasets();
      } catch (err) { toast(`批量转换失败：${err.message}`, true); }
    };
  }
  if($('#batchDownloadDatasets')) {
    $('#batchDownloadDatasets').onclick = () => {
      const selected = $$('#datasetRows input[type=checkbox]:checked').map(cb => cb.dataset.filename);
      return startDatasetDownload(selected, false);
    };
  }
  if($('#batchUploadDatasets')) {
    $('#batchUploadDatasets').onclick = async () => {
      const checked = $$('#datasetRows input[type=checkbox]:checked');
      if (!checked.length) return;
      const targets = checked.map(cb => ({
        id: cb.dataset.filename,
        identity: cb.dataset.filename,
        name: cb.dataset.displayName || cb.dataset.filename,
        format: cb.dataset.sourceFormat === 'LEROBOT_V3' ? 'LeRobot' : cb.dataset.sourceFormat || 'MCAP',
        source_format: cb.dataset.sourceFormat || 'MCAP',
      }));
      if (typeof window !== 'undefined' && window.storageUploadDatasets) {
        await window.storageUploadDatasets(targets);
      } else {
        await window.platformUploadBatch?.(targets, targets[0].source_format);
      }
    };
  }
  if($('#importMcapBtn') && $('#importMcapInput')) {
    $('#importMcapBtn').onclick = () => $('#importMcapInput').click();
    $('#importMcapInput').onchange = async () => {
      const file = $('#importMcapInput').files?.[0];
      if (!file) return;
      const formData = new FormData();
      formData.append('file', file);
      try {
        const res = await fetch('/api/recordings/upload', {
          method: 'POST',
          body: formData,
        });
        const data = await res.json();
        if (!res.ok) throw new Error(data.error || '上传失败');
        toast(`成功导入 MCAP 数据集：${data.filename}`);
        await loadDatasets();
      } catch (err) {
        toast(`导入失败：${err.message}`, true);
      } finally {
        $('#importMcapInput').value = '';
      }
    };
  }

  if($('#startReplayForm')) {
    $('#startReplayForm').onsubmit = async (e) => {
      e.preventDefault();
      const filename = $('#startReplayFilename').value;
      const mode = $('#startReplayMode').value;
      const speed = parseFloat($('#startReplaySpeed').value) || 1.0;
      const loop = $('#startReplayLoop').checked;

      try {
        await api('/api/replay/start', {
          method: 'POST',
          body: JSON.stringify({
            filename,
            speed,
            loop,
            mode,
          }),
        });
        closeSafeDialog($('#startReplayDialog'));
        toast(`已开始重放 ${filename} (${speed}x) · 遥操作已自动暂停以防冲突`);
        await refreshStatus({ background: true });
      } catch (err) {
        toast(`启动重放失败：${err.message}`, true);
      }
    };
  }

  if($('#pauseResumeReplayBtn')) {
    $('#pauseResumeReplayBtn').onclick = async () => {
      const isPaused = $('#pauseResumeReplayBtn').textContent.includes('继续');
      try {
        await api(isPaused ? '/api/replay/resume' : '/api/replay/pause', { method: 'POST' });
        await refreshStatus({ background: true });
      } catch (err) {
        toast(`操作失败：${err.message}`, true);
      }
    };
  }

  if($('#stopReplayBtn')) {
    $('#stopReplayBtn').onclick = async () => {
      try {
        await api('/api/replay/stop', { method: 'POST' });
        toast('重放已停止');
        await refreshStatus({ background: true });
      } catch (err) {
        toast(`停止失败：${err.message}`, true);
      }
    };
  }

  const replayHomeBtn = $('#replayHomeBtn');
  if (replayHomeBtn) {
    replayHomeBtn.onclick = async () => {
      if (replayHomeBtn.disabled || isControlBusy()) return;
      const preGuard = getSafetyGuardSnapshot();
      const confirmed = await openSafeConfirmDialog(
        '请确认机器人周围安全。执行后机器人将回到配置的初始位姿。',
        { title: '确认回初始位姿', confirmLabel: '执行回零', danger: true },
      );
      if (!confirmed) return;
      if (hasSafetyGuardChanged(preGuard) || safetyOutputEnabled === false) {
        toast('确认期间发生了新的急停或会话切换，已取消操作，请重新确认现场安全', true);
        return;
      }
      if (replayHomeBtn.disabled || isControlBusy()) return;
      replayHomeBtn.dataset.pending = 'true';
      replayHomeBtn.disabled = true;
      try {
        await api('/api/replay/home', {method: 'POST'});
        toast('回初始位姿指令已提交');
      } catch (error) {
        toast(error.message, true);
      } finally {
        delete replayHomeBtn.dataset.pending;
        replayHomeBtn.disabled = false;
        await refreshStatus({ background: true });
      }
    };
  }

  if($('#replaySpeedSelect')) {
    $('#replaySpeedSelect').onchange = async () => {
      const speed = parseFloat($('#replaySpeedSelect').value) || 1.0;
      const filename = $('#replayFileName').textContent;
      if (!filename) return;
      try {
        await api('/api/replay/start', {
          method: 'POST',
          body: JSON.stringify({
            filename,
            speed,
            loop: $('#replayLoopToggle').checked,
          }),
        });
        await refreshStatus({ background: true });
      } catch (err) {
        toast(`更改倍速失败：${err.message}`, true);
      }
    };
  }

  if($('#replayLoopToggle')) {
    $('#replayLoopToggle').onchange = async () => {
      const loop = $('#replayLoopToggle').checked;
      const speed = parseFloat($('#replaySpeedSelect').value) || 1.0;
      const filename = $('#replayFileName').textContent;
      if (!filename) return;
      try {
        await api('/api/replay/start', {
          method: 'POST',
          body: JSON.stringify({
            filename,
            speed,
            loop,
          }),
        });
        await refreshStatus({ background: true });
      } catch (err) {
        toast(`更改循环模式失败：${err.message}`, true);
      }
    };
  }

  if($('#stopButton'))$('#stopButton').onclick=toggleSafety;
  let sourceSwitchPending=false;
  const setControlSource=async source=>{
    if(sourceSwitchPending||isControlBusy())return;
    sourceSwitchPending=true;
    beginControlMutation();
    const buttons=$$('.source-switch button');
    const prevActive=buttons.find(b=>b.classList.contains('active'))?.dataset?.source||config?.ros?.command_mux?.source||'vr';
    syncControlBusyUi();
    for(const b of buttons)b.classList.toggle('active',b.dataset.source===source);
    let targetActive=source;
    try {
      const label=source==='motion'?'Move / Servo':source==='exoskeleton'?'外骨骼':'VR / IK';
      await api('/api/teleop/source',{method:'POST',body:JSON.stringify({source})});
      syncControlSourceState(source,{forceInput:true});
      toast(`控制源已切换为 ${label}`);
    }catch(error){
      targetActive=prevActive;
      for(const b of buttons)b.classList.toggle('active',b.dataset.source===prevActive);
      toast(error.message,true);
    }finally{
      sourceSwitchPending=false;
      endControlMutation();
      syncControlBusyUi();
      for(const b of buttons)b.classList.toggle('active',b.dataset.source===targetActive);
      await refreshStatus({ background: true });
    }
  };
  if($('#sourceVr'))$('#sourceVr').onclick=()=>setControlSource('vr');
  if($('#sourceMotion'))$('#sourceMotion').onclick=()=>setControlSource('motion');
  if($('#sourceExoskeleton'))$('#sourceExoskeleton').onclick=()=>setControlSource('exoskeleton');
  document.addEventListener('visibilitychange', () => {
    if (isPageVisible()) syncSafetyFreshness();
    updateDatasetPolling(location.hash.slice(1));
    updateStatusPolling({ immediate: isPageVisible() });
  });
  configureProfileDialog();
}

init();
