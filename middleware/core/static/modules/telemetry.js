import { computed, signal } from './signals.js';
import {
  $,
  $$,
  beginControlMutation,
  config,
  configActionInFlight,
  configActionInFlightSig,
  controlMutationDepthSig,
  controlMutationPending,
  endControlMutation,
  latestRecordingActive,
  latestRecordingActiveSig,
  openSafeConfirmDialog,
  profilesData,
  setControlMutationPending,
  setLatestRecordingActive,
  setLatestTopicHealth,
  setSafetyGeneration,
  setState,
  setText,
  setWs,
  setWsConnected,
  syncControlSourceState,
  ws,
  wsConnected,
  wsConnectedSig,
} from './state.js';
import { api, toast } from './api.js';
import { cameraMonitorShortSummary, cameraMonitorSummary, renderCameraStatus } from './camera.js';
import { renderRecordingExport, renderRecordingRules, updateReadinessBanner } from './recording.js';
import { renderStandardTopics } from './config.js';
import { datasetPageVisible, loadDatasets } from './datasets.js';

const STATUS_FALLBACK_POLL_MS = 3000;
let statusPollTimer = null;
let pendingVrPose = null;
let vrPoseFramePending = false;
let interventionPending = false;
let lastDatasetSyncKey = null;
const interventionPendingSig = signal(false);
const blockerActionPendingSig = signal(false);
const safetyStopInFlightSig = signal(false);
const safetyResumeInFlightSig = signal(false);
const blockerResumeInFlightSig = signal(false);
const safetyOutputEnabledSig = signal(null);
let interventionStatus = null;
let interventionCapture = null;
let latestRosSnapshot = null;
const jointMonitor = {command:new Map(), feedback:new Map()};
let jointMonitorRenderTimer = null;
let latestPipelineActionRate = null;
const simulationFrameListeners = new Set();
const simulationViewerState = { enabled: false, render_mode: 'web' };

export function createSimulationWsBridge() {
  return {
    subscribe(listener) {
      if (typeof listener !== 'function') return () => {};
      simulationFrameListeners.add(listener);
      return () => simulationFrameListeners.delete(listener);
    },
    setViewerEnabled(enabled, renderMode = 'web') {
      simulationViewerState.enabled = Boolean(enabled);
      simulationViewerState.render_mode = renderMode || 'web';
      if (ws && ws.readyState === 1) {
        try {
          ws.send(JSON.stringify({
            type: 'simulation_viewer',
            data: { enabled: simulationViewerState.enabled, render_mode: simulationViewerState.render_mode },
          }));
        } catch (_) {}
      }
    },
  };
}

export function renderControlRuntime(runtime) {
  const el=$('#controlRuntimeStatus');
  if(!el)return;
  const labels={running:'运行中',failed:'启动失败',stopped:'已停止',unmanaged:'未托管，需手动重启遥操入口'};
  el.textContent=runtime
    ?`控制进程：${labels[runtime.state]||runtime.state}；模型：${runtime.profile_id||'未选择'}${runtime.error?`；${runtime.error}`:''}`
    :'控制进程状态未知，尚未确认配置生效';
}


export function messageState(info) {
  if(!info?.has_data)return ['无数据','0.0 Hz','error'];
  if(info.state==='low_rate')return ['偏低',`${Number(info.hz||0).toFixed(1)} Hz`,'warning'];
  return ['正常',`${Number(info.hz||0).toFixed(1)} Hz`,'running'];
}

const NON_MUTATING_ACTION_IDS = new Set(['open_logs', 'open_config', 'open_topics', 'reclaim_storage']);

export const isControlBusySig = computed(() => (
  controlMutationDepthSig.value > 0
  || interventionPendingSig.value
  || blockerActionPendingSig.value
  || safetyStopInFlightSig.value
  || safetyResumeInFlightSig.value
));

export const isEmergencyStopModeSig = computed(() => (
  safetyOutputEnabledSig.value !== false
  || safetyResumeInFlightSig.value
  || blockerResumeInFlightSig.value
));

export function isControlBusy() {
  return (
    isControlBusySig.value
    || controlMutationPending
    || interventionPending
    || blockerActionPending
    || safetyRequestPending
  );
}

let safetyStopInFlight = false;
let safetyResumeInFlight = false;
let blockerResumeInFlight = false;
let latestReplayWaiting = false;
let controlReadinessReason = '';
let latestSafetyGeneration = null;
let latestSafetySessionId = '';
let latestSafetySessionStartedAt = null;
const retiredSafetySessions = new Set();
let activeSafetyResumeAbort = null;
let clientSafetyStopSeq = 0;
let statusMutationSeq = 0;
let nextStatusFetchId = 0;
let latestAppliedStatusFetchId = 0;
let wsReconnectTimer = null;
let safetyFreshnessTimer = null;

export function getSafetyGuardSnapshot() {
  return {
    stopSeq: clientSafetyStopSeq,
    safetyGen: latestSafetyGeneration,
    sessionId: latestSafetySessionId,
  };
}

export function hasSafetyGuardChanged(snapshot) {
  if (!snapshot) return false;
  return (
    clientSafetyStopSeq !== snapshot.stopSeq
    || latestSafetyGeneration !== snapshot.safetyGen
    || latestSafetySessionId !== snapshot.sessionId
  );
}

function stopSafetyFreshnessTimer() {
  if (safetyFreshnessTimer !== null && typeof clearInterval === 'function') {
    clearInterval(safetyFreshnessTimer);
  }
  safetyFreshnessTimer = null;
}

function ensureSafetyFreshnessTimer() {
  if (safetyFreshnessTimer !== null || typeof setInterval !== 'function') return;
  safetyFreshnessTimer = setInterval(syncSafetyFreshness, 1000);
  if (safetyFreshnessTimer && typeof safetyFreshnessTimer.unref === 'function') {
    safetyFreshnessTimer.unref();
  }
}

export function syncSafetyFreshness() {
  if (
    safetyOutputEnabled === false
    && safetyStatusReceivedAt > 0
    && Date.now() - safetyStatusReceivedAt > 3000
  ) {
    renderSafetyButton({});
    return false;
  }
  if (safetyOutputEnabled !== false) {
    stopSafetyFreshnessTimer();
  }
  return true;
}

function bumpStatusMutationSeq() {
  statusMutationSeq += 1;
  return statusMutationSeq;
}

async function fetchStatusSnapshot({ background = false, timeoutMs = 4000, allowDuringMutation = false } = {}) {
  const fetchId = ++nextStatusFetchId;
  const startedMutationSeq = statusMutationSeq;
  const opts = {};
  if (background) opts._background = true;
  if (timeoutMs > 0) opts._timeoutMs = timeoutMs;
  const data = await api('/api/status', opts);
  if (!allowDuringMutation && startedMutationSeq !== statusMutationSeq) {
    return null;
  }
  if (fetchId < latestAppliedStatusFetchId) {
    return null;
  }
  latestAppliedStatusFetchId = fetchId;
  return data;
}

function syncControlSignals() {
  interventionPendingSig.value = Boolean(interventionPending);
  blockerActionPendingSig.value = Boolean(blockerActionPending);
  safetyStopInFlightSig.value = Boolean(safetyStopInFlight);
  safetyResumeInFlightSig.value = Boolean(safetyResumeInFlight);
  blockerResumeInFlightSig.value = Boolean(blockerResumeInFlight);
  safetyOutputEnabledSig.value = safetyOutputEnabled;
}

function updateSafetyPendingFlag() {
  safetyRequestPending = safetyStopInFlight || safetyResumeInFlight;
  syncControlSignals();
}

function isEmergencyStopMode() {
  safetyOutputEnabledSig.value = safetyOutputEnabled;
  blockerResumeInFlightSig.value = Boolean(blockerResumeInFlight);
  safetyResumeInFlightSig.value = Boolean(safetyResumeInFlight);
  return isEmergencyStopModeSig.value;
}

function syncSafetyButtonDisabled() {
  const button = $('#stopButton');
  if (!button) return;
  if (isEmergencyStopMode()) {
    button.disabled = safetyStopInFlight;
    button.className = 'danger';
    button.textContent = safetyStopInFlight
      ? '正在处理…'
      : (safetyOutputEnabled === null && !safetyResumeInFlight && !blockerResumeInFlight
        ? '急停状态未知'
        : '急停');
  } else {
    button.disabled = safetyStopInFlight || isControlBusy() || Boolean(controlReadinessReason);
    button.className = 'primary';
    button.textContent = safetyResumeInFlight
      ? '正在处理…'
      : (controlReadinessReason ? '等待控制就绪' : latestReplayWaiting ? '恢复遥操作' : '解除急停');
  }
}

function syncBlockerActionDisabled() {
  if (typeof document?.querySelectorAll !== 'function') return;
  const busy = isControlBusy();
  for (const btn of $$('#globalBlockerActions button[data-action-id], #alertPopupStack button[data-action-id]')) {
    const actId = String(btn?.dataset?.actionId || '');
    if (NON_MUTATING_ACTION_IDS.has(actId)) {
      btn.disabled = false;
      continue;
    }
    btn.disabled = busy;
  }
}

export function syncConfigActionButtons() {
  const busy = configActionInFlightSig.value || configActionInFlight || isControlBusy();
  const profileSelect = $('#robotProfileSelect');
  const hasProfileSelect = Boolean(profileSelect);
  const selectedProfile = hasProfileSelect
    ? (profilesData?.profiles || []).find(item => item.id === profileSelect.value)
    : null;
  const activateBtn = $('#activateProfile');
  if (activateBtn) {
    activateBtn.disabled = busy || (hasProfileSelect && (!selectedProfile || selectedProfile.schema === 'invalid'));
  }
  const deleteBtn = $('#deleteProfile');
  if (deleteBtn) {
    deleteBtn.disabled = busy || (hasProfileSelect && !selectedProfile);
  }
  for (const id of ['saveConfig', 'saveCameras', 'resetSafetyTuningDefaults']) {
    const btn = $('#' + id);
    if (btn) btn.disabled = busy;
  }
  const saveRec = $('#saveRecording');
  if (saveRec) saveRec.disabled = busy || latestRecordingActiveSig.value || latestRecordingActive;
}

export function syncControlBusyUi() {
  syncControlSignals();
  syncSafetyButtonDisabled();
  syncConfigActionButtons();
  if (typeof document?.querySelectorAll === 'function') {
    renderIntervention(interventionStatus, interventionCapture);
    if (latestRosSnapshot) {
      renderCommandMux(latestRosSnapshot);
    }
  }
  syncBlockerActionDisabled();
}

export function renderIntervention(status,capture) {
  interventionStatus=status;
  interventionCapture=capture;
  const state=status?.state||'OFF';
  const needsRestart=Boolean(status?.state)&&typeof status.dagger_enabled!=='boolean';
  const dagger=needsRestart?state!=='OFF':Boolean(status?.dagger_enabled);
  const supported=!needsRestart&&(status?.required_peers||['motion','teleop']).every(peer=>Boolean(status?.peers?.[peer]));
  const recording=status?.recording_enabled!==false;
  const captureReady=!dagger||!recording||Boolean(capture?.ready);
  const busy=isControlBusy();
  for(const button of $$('.source-switch button'))button.disabled=busy||state!=='OFF';
  setText('#controlSourceHint',state==='OFF'?'选择普通控制源，或点击“开始模型控制”允许推理端下发动作。':
    dagger?'DAgger 已开启：右 Grip 接管，松开交还模型。':'模型控制已开启，DAgger 关闭：手柄不会抢占模型。');
  const homeButton=$('#interventionHome');
  const canHome=!needsRestart&&(state==='OFF'||(dagger&&state==='MANUAL'&&Boolean(status?.gripped)));
  if(homeButton)homeButton.disabled=busy||!canHome;
  const resetInfBtn=$('#interventionResetInference');
  if(resetInfBtn)resetInfBtn.disabled=busy;
  const captureMode=$('#interventionCaptureMode');
  if(captureMode) {
    if(capture?.capture_mode)captureMode.value=capture.capture_mode;
    captureMode.disabled=!recording||busy||dagger;
    renderInterventionCaptureHint();
  }
  const labels={OFF:'模型控制未开启',HOLD:'机器人已暂停',AUTO:'模型控制中',TAKEOVER:'正在接管',MANUAL:'手柄控制中',RETURNING:'等待模型控制授权',FAULT:'故障暂停',ESTOP:'急停暂停'};
  setText('#interventionState',labels[state]||state);
  const details=[dagger?'DAgger 已开启':'DAgger 已关闭'];
  if(state==='OFF')details.push(supported?'可先点击“回零”复位，或点击“开始模型控制”允许推理端下发动作；需要人工接管时再开启 DAgger。':'等待控制后端就绪（不要求头显在线）。');
  else if(state==='AUTO')details.push('推理端可下发动作');
  else if(state==='HOLD')details.push('点击“继续模型控制”恢复动作');
  if(dagger) {
    details.push(!recording?'自动录制已关闭；左 X 开始录制，左 Y 停止录制':capture?.capture_mode==='full_session'?'正在连续录制整个会话':`仅人工接管片段 · 可用片段 ${capture?.prepared_slots||0}`);
    if(status?.preparing_capture)details.push('等待采集准备，暂不可接管');
    if(!status?.input_valid)details.push('VR 未就绪，暂不可接管；模型控制不受影响');
    else if(!status.input_armed)details.push('先松开右 Grip，再握持接管');
    if(state==='MANUAL')details.push('保持右 Grip 时可回零；松开会取消回零并交还模型');
    if(capture?.sources?.issues?.length)details.push('等待采集：'+capture.sources.issues.join('、'));
  }
  if(state==='FAULT'||state==='ESTOP')details.push(status?.reason||'', '排除故障后复位，再点击“继续模型控制”；复位本身不恢复动作');
  if(capture?.error)details.push(capture.error);
  if(status?.recording_error)details.push(status.recording_error);
  if(status?.legacy_control?.recent_rejection)details.push('最近目标拒绝：'+status.legacy_control.recent_rejection);
  setText('#interventionReadiness',needsRestart?'请在空闲时重启 HC 遥操作会话，以启用独立的模型控制和 DAgger 按钮。':interventionPending?'正在处理请求…':details.filter(Boolean).join(' · '));
  for(const button of $$('[data-intervention]')) {
    const action=button.dataset.intervention;
    if(action==='start_model')button.textContent=state==='OFF'?'开始模型控制':'继续模型控制';
    const allowed={
      start_model:(state==='OFF'||state==='HOLD')&&supported&&captureReady&&!(dagger&&status?.input_valid&&status?.gripped),
      enable_dagger:!dagger&&(state==='AUTO'||state==='HOLD')&&supported,
      disable_dagger:!needsRestart&&dagger,
      hold:!['OFF','HOLD','FAULT','ESTOP'].includes(state),
      recover:['FAULT','ESTOP'].includes(state)&&!(dagger&&status?.input_valid&&status?.gripped),
      disable:state!=='OFF',
    };
    button.disabled=busy||!allowed[action];
  }
  syncBlockerActionDisabled();
}

export function humanizeInterventionError(message) {
  const raw = String(message || '').trim();
  if (!raw) return '操作未完成，请稍后重试';
  if (/safety stop is active/i.test(raw)) {
    return '安全急停仍处于锁定状态，请先点击“解除急停”后再执行故障复位或启动模型控制';
  }
  if (/feedback or control participants are not ready/i.test(raw)) {
    if (safetyOutputEnabled === false) {
      return '安全急停仍处于锁定状态，请先点击“解除急停”后再开始模型控制';
    }
    return '控制反馈或参与节点未就绪，请检查 HC_X1 关节反馈、控制后端与急停状态';
  }
  if (/capture, feedback or control participants are not ready/i.test(raw)) {
    if (safetyOutputEnabled === false) {
      return '安全急停仍处于锁定状态，请先点击“解除急停”，再确认反馈与录制就绪';
    }
    return '录制准备、关节反馈或参与节点未就绪，请检查控制状态后重试';
  }
  if (/fault conditions have not cleared/i.test(raw)) {
    return '底层故障条件尚未解除，请先解除急停或执行机械臂清错后再复位';
  }
  if (/start model control before enabling dagger/i.test(raw)) {
    return '请先点击“开始模型控制”，再开启 DAgger';
  }
  if (/release the active manual grip before starting/i.test(raw)) {
    return '请先松开右 Grip，再启动模型控制';
  }
  if (/start requires hold and completed preparation/i.test(raw)) {
    return '请等待当前准备工作完成且机器人处于暂停状态后再启动';
  }
  if (/stop replay before/i.test(raw)) {
    return '请先停止当前数据集回放，再切换模型控制或 DAgger';
  }
  if (/dagger requires control participants/i.test(raw)) {
    return 'DAgger 所需的控制节点尚未全部上线，请检查控制进程与推理端';
  }
  return raw;
}

async function postInterventionAction(actionName, extraBody = {}) {
  const send = async (status) => {
    // getRandomValues also works on the LAN HTTP origins used by the Dashboard.
    const requestId = Array.from(crypto.getRandomValues(new Uint8Array(16)), b => b.toString(16).padStart(2, '0')).join('');
    return api('/api/control/intervention/' + actionName, {
      method: 'POST',
      body: JSON.stringify({
        request_id: requestId,
        session_id: status.session_id,
        ...extraBody,
        expected_epoch: status.epoch,
      }),
    });
  };
  const hasValidCached = (
    interventionStatus
    && typeof interventionStatus.epoch === 'number'
    && typeof interventionStatus.session_id === 'string'
    && interventionStatus.session_id.length > 0
  );
  const current = hasValidCached
    ? interventionStatus
    : await api('/api/control/ownership');
  try {
    return await send(current);
  } catch (err) {
    if (/stale session or epoch/i.test(String(err?.message || ''))) {
      // Never silently retry a mutating control action against a new epoch.
      try {
        const fresh = await api('/api/control/ownership');
        renderIntervention(fresh, fresh?.capture);
      } catch (_) {}
      throw new Error('控制会话或状态已变化，界面已刷新，请确认最新状态后再操作');
    }
    throw err;
  }
}

let blockerActionPending = false;
export async function executeBlockerAction(actionId) {
  if (actionId === 'open_logs') {
    window.location.hash = '#logs';
    window.TeleopDiagnosticLogs?.panel?.refresh?.();
    return;
  }
  if (actionId === 'open_config') {
    window.location.hash = '#config';
    return;
  }
  if (actionId === 'open_topics') {
    window.location.hash = '#topics';
    return;
  }
  if (actionId === 'reclaim_storage') {
    try {
      const res = await api('/api/recording/storage/reclaim', {
        method: 'POST',
        body: JSON.stringify({ aggressive: true }),
      });
      const freed = res?.freed_human || '0 B';
      const bsCount = Number(res?.bundle_sources?.reclaimed_count || 0);
      const logCount = Number(res?.teleop_logs?.removed_count || 0);
      toast(
        freed !== '0 B'
          ? `已回收 ${freed}（源包 ${bsCount} 个，旧日志 ${logCount} 组）`
          : '当前无更多可回收的已验证源包或过期日志'
      );
      const fresh = await fetchStatusSnapshot({ background: true, timeoutMs: 4000, allowDuringMutation: true });
      if (fresh) renderStatus(fresh);
    } catch (error) {
      toast(error.message || '回收空间失败', true);
    }
    return;
  }
  if (isControlBusy()) return;
  if (actionId === 'clear_arms') {
    const preGuard = getSafetyGuardSnapshot();
    const confirmed = await openSafeConfirmDialog(
      '请确认机器人周围安全且实体急停已旋出。确定执行双臂清错吗？',
      { title: '确认机械臂清错', confirmLabel: '执行清错' },
    );
    if (!confirmed) return;
    if (hasSafetyGuardChanged(preGuard)) {
      toast('确认期间发生了新的急停或会话切换，已取消操作，请重新确认现场安全', true);
      return;
    }
  }
  if (actionId === 'restart_control') {
    const preGuard = getSafetyGuardSnapshot();
    const confirmed = await openSafeConfirmDialog(
      '确认重启托管控制进程？重启完成后需人工解除急停。',
      { title: '确认重启控制进程', confirmLabel: '确认重启', danger: true },
    );
    if (!confirmed) return;
    if (hasSafetyGuardChanged(preGuard)) {
      toast('确认期间发生了新的急停或会话切换，已取消操作，请重新确认现场安全', true);
      return;
    }
  }
  if (isControlBusy()) return;
  if (
    actionId === 'resume_safety'
    && (
      safetyOutputEnabled !== false
      || safetyStatusReceivedAt <= 0
      || Date.now() - safetyStatusReceivedAt > 3000
    )
  ) {
    if (safetyOutputEnabled === true && safetyStatusReceivedAt > 0 && Date.now() - safetyStatusReceivedAt <= 3000) {
      toast('当前控制输出已开启，无需重复解除急停');
      return;
    }
    renderSafetyButton({});
    try {
      const fresh = await fetchStatusSnapshot({ timeoutMs: 4000 });
      if (fresh) renderStatus(fresh);
      toast('安全状态已过期，已重新同步当前状态，请确认后再操作');
    } catch (error) {
      toast(error.message, true);
    }
    return;
  }
  blockerActionPending = true;
  beginControlMutation();
  bumpStatusMutationSeq();
  syncControlBusyUi();
  let shouldRefresh = false;
  let handledResumeSettlement = false;
  const resumeStopSeq = clientSafetyStopSeq;
  try {
    if (actionId === 'resume_safety') {
      const resumeController = typeof AbortController === 'function' ? new AbortController() : null;
      if (activeSafetyResumeAbort) {
        try { activeSafetyResumeAbort.abort(); } catch (_) {}
      }
      activeSafetyResumeAbort = resumeController;
      blockerResumeInFlight = true;
      syncControlBusyUi();
      const resumeBody = {reason: 'dashboard blocker resume'};
      if (typeof latestSafetyGeneration === 'number') {
        resumeBody.safety_generation = latestSafetyGeneration;
      }
      try {
        await api('/api/safety/resume', {
          method: 'POST',
          body: JSON.stringify(resumeBody),
          _timeoutMs: 5000,
          ...(resumeController ? {signal: resumeController.signal} : {}),
        });
      } catch (err) {
        if (resumeController?.signal?.aborted || resumeStopSeq !== clientSafetyStopSeq || safetyStopInFlight) {
          handledResumeSettlement = true;
          return;
        }
        throw err;
      } finally {
        if (activeSafetyResumeAbort === resumeController) {
          activeSafetyResumeAbort = null;
        }
      }
      if (resumeController?.signal?.aborted || resumeStopSeq !== clientSafetyStopSeq || safetyStopInFlight) {
        handledResumeSettlement = true;
        return;
      }
      toast('已请求解除急停，正在刷新状态');
      handledResumeSettlement = true;
      bumpStatusMutationSeq();
      try {
        const status = await fetchStatusSnapshot({ background: true, timeoutMs: 4000, allowDuringMutation: true });
        blockerResumeInFlight = false;
        blockerActionPending = false;
        endControlMutation();
        if (!safetyStopInFlight && resumeStopSeq === clientSafetyStopSeq && status) {
          renderStatus(status);
        }
        syncControlBusyUi();
      } catch (statusErr) {
        blockerResumeInFlight = false;
        blockerActionPending = false;
        endControlMutation();
        if (!safetyStopInFlight && resumeStopSeq === clientSafetyStopSeq) {
          renderSafetyButton({});
          toast(statusErr.message, true);
        }
        syncControlBusyUi();
      }
      return;
    }
    if (actionId === 'clear_arms') {
      shouldRefresh = true;
      const res = await api('/api/teleop/clear_errors', {
        method: 'POST',
        body: JSON.stringify({side: 'both'}),
      });
      toast(res.message || '已下发机械臂清错指令');
      return;
    }
    if (actionId === 'switch_source_vr') {
      shouldRefresh = true;
      await api('/api/teleop/source', {
        method: 'POST',
        body: JSON.stringify({source: 'vr'}),
      });
      syncControlSourceState('vr', {forceInput: true});
      toast('已请求切回 VR 控制源');
      return;
    }
    if (actionId === 'recover_intervention') {
      shouldRefresh = true;
      const result = await postInterventionAction('recover');
      renderIntervention(result.ownership, result.capture);
      const nextState = String(result?.ownership?.state || '').toUpperCase();
      if (nextState === 'FAULT' || nextState === 'ESTOP') {
        toast('已提交故障复位请求，正在等待底层故障解除确认');
      } else {
        toast('已执行故障复位');
      }
      return;
    }
    if (actionId === 'reset_inference') {
      shouldRefresh = true;
      // TODO(inference-reset): 待推理端订阅 /control/motion/reset 后实现端到端自动会话重置。
      const res = await api('/api/control/inference/reset', {
        method: 'POST',
        body: JSON.stringify({reason: 'dashboard blocker reset'}),
      });
      toast(res.message || '已发布重置请求，待推理端支持自动重置');
      return;
    }
    if (actionId === 'restart_control') {
      shouldRefresh = true;
      const res = await api('/api/control/restart', {method: 'POST'});
      toast(res.message || '控制进程已重启');
      return;
    }
  } catch (error) {
    if (actionId === 'resume_safety') {
      handledResumeSettlement = true;
      bumpStatusMutationSeq();
      if (!safetyStopInFlight && resumeStopSeq === clientSafetyStopSeq) {
        toast(humanizeInterventionError(error.message), true);
      }
      try {
        const status = await fetchStatusSnapshot({ background: true, timeoutMs: 4000, allowDuringMutation: true });
        blockerResumeInFlight = false;
        blockerActionPending = false;
        endControlMutation();
        if (!safetyStopInFlight && resumeStopSeq === clientSafetyStopSeq && status) {
          renderStatus(status);
        }
        syncControlBusyUi();
      } catch (_) {
        blockerResumeInFlight = false;
        blockerActionPending = false;
        endControlMutation();
        if (!safetyStopInFlight && resumeStopSeq === clientSafetyStopSeq) renderSafetyButton({});
        syncControlBusyUi();
      }
      return;
    }
    shouldRefresh = true;
    toast(humanizeInterventionError(error.message), true);
  } finally {
    if (!handledResumeSettlement || blockerResumeInFlight || blockerActionPending) {
      if (blockerActionPending) {
        endControlMutation();
      }
      blockerResumeInFlight = false;
      blockerActionPending = false;
      bumpStatusMutationSeq();
      syncControlBusyUi();
    }
    if (shouldRefresh) {
      void refreshStatus().catch(() => {});
    }
  }
}

if (typeof globalThis !== 'undefined') {
  globalThis.TeleopBlockerAction = executeBlockerAction;
  globalThis.TeleopIsControlBusy = isControlBusy;
  globalThis.hcSignals = {
    isControlBusy: isControlBusySig,
    isEmergencyStopMode: isEmergencyStopModeSig,
    wsConnected: wsConnectedSig,
  };
}

export function bindInterventionControls() {
  const resetInfBtn = $('#interventionResetInference');
  if (resetInfBtn) resetInfBtn.onclick = async () => {
    if (isControlBusy()) return;
    interventionPending = true;
    beginControlMutation();
    setText('#interventionError', '');
    syncControlBusyUi();
    try {
      // TODO(inference-reset): 待推理端订阅 /control/motion/reset 后实现端到端自动会话重置。
      const res = await api('/api/control/inference/reset', {
        method: 'POST',
        body: JSON.stringify({reason: 'dashboard intervention panel reset'}),
      });
      toast(res.message || '已发布重置请求，待推理端支持自动重置');
    } catch (error) {
      const msg = humanizeInterventionError(error.message);
      setText('#interventionError', '重置失败：' + msg);
      toast(msg, true);
    } finally {
      interventionPending = false;
      endControlMutation();
      syncControlBusyUi();
    }
  };
  const homeButton=$('#interventionHome');
  if(homeButton)homeButton.onclick=async()=>{
    if(isControlBusy()||homeButton.disabled)return;
    interventionPending=true;
    beginControlMutation();
    setText('#interventionError','');
    syncControlBusyUi();
    try {
      await api('/api/teleop/home',{method:'POST'});
    } catch(error) {
      setText('#interventionError','回零未完成：'+error.message);
    } finally {
      interventionPending=false;
      endControlMutation();
      syncControlBusyUi();
    }
  };
  const captureMode=$('#interventionCaptureMode');
  if(captureMode)captureMode.onchange=renderInterventionCaptureHint;
  for(const button of $$('[data-intervention]'))button.onclick=async()=>{
    if(isControlBusy())return;
    interventionPending=true;
    beginControlMutation();
    setText('#interventionError','');
    syncControlBusyUi();
    try {
      const extra = button.dataset.intervention==='enable_dagger'
        ? {capture_mode:captureMode?.value||'corrections_only'}
        : {};
      const result=await postInterventionAction(button.dataset.intervention, extra);
      renderIntervention(result.ownership,result.capture);
    } catch(error) {
      const friendly=humanizeInterventionError(error.message);
      setText('#interventionError','操作未完成：'+friendly);
      toast(friendly,true);
      try {
        const status=await api('/api/control/ownership');
        renderIntervention(status,status.capture);
      } catch(_) {}
    } finally {
      interventionPending=false;
      endControlMutation();
      syncControlBusyUi();
    }
  };
}

export function renderInterventionCaptureHint() {
  if(interventionStatus?.recording_enabled===false) {
    setText('#interventionCaptureHint','自动录制已关闭：接管与交还不会自动创建录制；手柄左 X 开始录制，左 Y 停止录制，与普通遥操作相同。');
    return;
  }
  const full=$('#interventionCaptureMode')?.value==='full_session';
  setText('#interventionCaptureHint',full?
    '从启用 DAgger 到退出 DAgger 连续录制，包括模型动作执行、人工接管和暂停，并保留接管标记；使用“话题录制”中勾选的数据项。':
    '自动录制开启时，每次人工接管（含接管回零）单独保存；使用“话题录制”中勾选的数据项。');
}

export function renderCommandMux(ros) {
  const mux=ros.command_mux||{};
  const source=mux.source||'vr';
  const ownershipActive = Boolean(ros?.ownership && ros.ownership.state && ros.ownership.state !== 'OFF');
  if (ros?.state === 'running' && typeof mux.source === 'string' && !ownershipActive) {
    syncControlSourceState(mux.source, {forceInput: false});
  }
  const sourceLabel=source==='motion'?'Move / Servo':source==='exoskeleton'?'外骨骼':'VR / IK';
  setText('#controlSourceState',sourceLabel);
  setText('#controlSourceMeta',mux.output_enabled===false?'急停门控已关闭':'命令输出已使能');
  const sourceState=$('#controlSourceState');
  if(sourceState)sourceState.className=mux.output_enabled===false?'error':'running';
  for(const button of $$('.source-switch button')) {
    button.classList.toggle('active',button.dataset.source===source);
    button.disabled=isControlBusy()||Boolean(ros.ownership && ros.ownership.state!=='OFF');
  }
  setText('#vrCommandTopic',mux.vr_topic||'/control/vr/joint_states');
  setText('#exoCommandTopic',mux.exoskeleton_topic||'/control/exoskeleton/joint_states');
  setText('#outputCommandTopic',mux.output_topic||'/action/joint_states');
  if($('#vrCommandTopic'))$('#vrCommandTopic').title=mux.vr_topic||'/control/vr/joint_states';
  if($('#exoCommandTopic'))$('#exoCommandTopic').title=mux.exoskeleton_topic||'/control/exoskeleton/joint_states';
  if($('#outputCommandTopic'))$('#outputCommandTopic').title=mux.output_topic||'/action/joint_states';
  setText('#muxForwarded',String(mux.forwarded||0));
  setText('#hardwareReadyState',mux.hardware_ready===true?'就绪':mux.hardware_ready===false?'未就绪':'未知');
  setText('#hardwareReadyAge',Number.isFinite(mux.hardware_ready_age)?mux.hardware_ready_age.toFixed(3)+' s':'未知');
  setText('#muxRejected',String(mux.rejected||0));
  const sourceStatus=(name,label)=>{
    const age=mux.last_received_age?.[name];
    const count=mux.received?.[name]||0;
    return age!==null&&age!==undefined&&age<=1.8?`${label} · ${count} 帧`:`无数据 · ${count} 帧`;
  };
  setText('#vrSourceStatus',sourceStatus('vr','输入正常'));
  setText('#exoSourceStatus',sourceStatus('exoskeleton','输入正常'));
  const badge=$('#muxSafetyBadge');
  if(badge){
    badge.textContent=mux.output_enabled===false?'急停：禁止转发':`${sourceLabel} 已选中`;
    badge.className=mux.output_enabled===false?'tag danger-tag':'tag';
  }
}

export function renderJointMonitor() {
  const body=$('#jointMonitorRows');
  if(!body)return;
  const names=[...new Set([...jointMonitor.command.keys(),...jointMonitor.feedback.keys()])];
  body.textContent='';
  if(!names.length){
    const row=document.createElement('tr'),cell=document.createElement('td');
    cell.colSpan=6; cell.className='empty-monitor'; cell.textContent='等待 JointState 消息…';
    row.append(cell); body.append(row); setText('#jointMonitorCount','0 个关节'); return;
  }
  const format=value=>Number.isFinite(value)?value.toFixed(4):'--';
  const degrees=value=>Number.isFinite(value)?(value*180/Math.PI).toFixed(2):'--';
  for(const name of names){
    const command=jointMonitor.command.get(name);
    const feedback=jointMonitor.feedback.get(name);
    const error=Number.isFinite(command)&&Number.isFinite(feedback)?command-feedback:NaN;
    const row=document.createElement('tr');
    for(const value of [name,format(command),degrees(command),format(feedback),degrees(feedback),degrees(error)]){
      const cell=document.createElement('td'); cell.textContent=value; row.append(cell);
    }
    if(Number.isFinite(error)&&Math.abs(error)>0.08)row.className='joint-error';
    body.append(row);
  }
  setText('#jointMonitorCount',`${names.length} 个关节`);
}

export function scheduleJointMonitorRender() {
  if(jointMonitorRenderTimer!==null)return;
  jointMonitorRenderTimer=setTimeout(()=>{
    jointMonitorRenderTimer=null;
    if(!$('#overview')?.classList.contains('hidden'))renderJointMonitor();
  },100);
}

export function updateJointMonitor(event,kind) {
  const names=event.payload?.name||[], positions=event.payload?.position||[];
  if(!Array.isArray(names)||!Array.isArray(positions)||names.length!==positions.length)return;
  const target=kind==='command'?jointMonitor.command:jointMonitor.feedback;
  target.clear();
  names.forEach((name,index)=>{
    const value=positions[index];
    if(typeof value==='number'&&Number.isFinite(value))target.set(String(name),value);
  });
  scheduleJointMonitorRender();
}

export function renderControlPipeline(ros) {
  const health=ros.topic_health||{}, mux=ros.command_mux||{};
  const arms=mux.channels?.arms;

  const topicRate=(topic,target)=>{
    const item=health[topic];
    return {hz:item?.has_data?Number(item.hz||0):0,target,hasData:Boolean(item?.has_data),
      gap:Number.isFinite(item?.max_gap_ms)?Number(item.max_gap_ms):null};
  };
  const armRate=(direction)=>({hz:Number(arms[direction+'_hz']||0),target:100,
    hasData:arms['last_'+direction+'_age']!==null&&Number(arms['last_'+direction+'_age'])<=1.8,
    gap:direction==='forwarded'&&Number.isFinite(arms.max_publication_gap_ms)?arms.max_publication_gap_ms:null});
  const stages=[
    ['pipelineVr',topicRate('/vrdata',60)],
    ['pipelineSolver',topicRate('/control/solver/joint_targets',100)],
    ['pipelineMux',arms?armRate('received'):{hz:0,target:100,hasData:false,gap:null}],
    ['pipelineAction',arms?armRate('forwarded'):topicRate('/action/joint_states',100)],
    ['pipelineFeedback',topicRate('/observation/joint_states',100)],
  ];
  const paused=mux.output_enabled===false;
  for(const [id,item] of stages) {
    const element=$('#'+id), rate=$('#'+id+'Rate'), meta=$('#'+id+'Meta');
    if(!element||!rate)continue;
    const ratio=item.target?item.hz/item.target:0;
    const optionalUnavailable=id==='pipelineSolver'&&!item.hasData;
    const state=optionalUnavailable?'neutral':!item.hasData?'bad':ratio>=.8?'good':ratio>=.5?'warn':'bad';
    element.className=`pipeline-stage ${paused&&id!=='pipelineVr'?'idle':state}`;
    rate.textContent=item.hasData?`${item.hz.toFixed(1)} Hz`:optionalUnavailable?'未监控':'无数据';
    if(meta) {
      const base=meta.dataset.base||(meta.dataset.base=meta.textContent);
      meta.textContent=`${base}${item.gap!==null?` · 最大间隔 ${item.gap.toFixed(1)} ms`:''}`;
    }
  }

  const vr=stages[0][1], solver=stages[1][1], input=stages[2][1], action=stages[3][1], feedback=stages[4][1];
  latestPipelineActionRate=action.hasData?action.hz:null;
  let state='good', label='链路稳定', diagnosis='控制命令与硬件反馈频率正常。';
  if(ros.state!=='running') {state='bad';label='ROS 异常';diagnosis='ROS 2 中间件未正常运行。';}
  else if(paused) {state='idle';label='输出已暂停';diagnosis='命令输出当前被急停门控关闭。';}
  else if(!vr.hasData||vr.hz<30) {state='bad';label='VR 输入异常';diagnosis='VR 姿态数据不足，检查头显连接和跟踪状态。';}
  else if(solver.hasData&&solver.hz<80) {state='warn';label='逆解掉速';diagnosis='VR 输入正常，但逆解输出未达到 80 Hz。';}
  else if(!input.hasData) {state='idle';label='等待采样';diagnosis='正在计算命令仲裁的实时接收率。';}
  else if(input.hasData&&input.hz<80) {state='warn';label='控制节点掉速';diagnosis='逆解正常，但控制节点送入命令仲裁的频率偏低。';}
  else if(!action.hasData||action.hz<80) {state='bad';label='命令转发掉速';diagnosis='上游控制正常，但最终下发频率偏低，请检查命令仲裁。';}
  else if(!feedback.hasData||feedback.hz<80) {state='bad';label='硬件反馈掉速';diagnosis='命令下发正常，但硬件反馈频率偏低。';}
  const rejected=Number(mux.rejected||0), forwardedTotal=Number(mux.forwarded||0);
  const total=rejected+forwardedTotal;
  const rejectText=total?`各关节通道累计转发合计 ${forwardedTotal.toLocaleString()}，拒绝 ${rejected.toLocaleString()}。`:'';
  const banner=$('#controlPipelineDiagnosis'), badge=$('#controlPipelineBadge');
  if(banner){banner.className=`pipeline-diagnosis ${state}`;banner.querySelector('span').textContent=`${diagnosis} ${rejectText}`.trim();}
  if(badge){badge.textContent=label;badge.className=`tag pipeline-badge ${state}`;}
}

export let safetyOutputEnabled=null;
export let safetyRequestPending=false;
export let safetyStatusReceivedAt=0;

export function renderSafetyButton(ros, replayWaiting = false, readiness = null) {
  latestReplayWaiting = Boolean(replayWaiting);
  controlReadinessReason = readiness?.ready === false ? readiness.reason || '正在等待控制就绪' : '';
  const button=$('#stopButton');
  if(!button)return;
  const enabled=ros?.command_mux?.output_enabled;
  const ownershipState=ros?.ownership?.state;
  const handover=ownershipState==='TAKEOVER'||ownershipState==='RETURNING';
  const effectiveEnabled=typeof enabled==='boolean'?(enabled||handover):null;
  safetyOutputEnabled=ros?.state==='running'&&typeof effectiveEnabled==='boolean'?effectiveEnabled:null;
  safetyOutputEnabledSig.value=safetyOutputEnabled;
  safetyStatusReceivedAt=safetyOutputEnabled!==null?Date.now():0;
  if (safetyOutputEnabled === false) {
    ensureSafetyFreshnessTimer();
  } else {
    stopSafetyFreshnessTimer();
  }
  syncSafetyButtonDisabled();
  button.title=(!isEmergencyStopMode() && controlReadinessReason) || '状态来自中间件命令输出开关，不代表实体硬件急停按钮状态';
}

export async function toggleSafety() {
  const emergencyStop = isEmergencyStopMode();
  if (emergencyStop) {
    try { document.getElementById?.('hcSafeConfirmDialog')?._hcSafeConfirmCancel?.(); } catch (_) {}
    if (safetyStopInFlight) return;
    clientSafetyStopSeq += 1;
    bumpStatusMutationSeq();
    if (activeSafetyResumeAbort) {
      try { activeSafetyResumeAbort.abort(); } catch (_) {}
      activeSafetyResumeAbort = null;
    }
    safetyStopInFlight = true;
    updateSafetyPendingFlag();
    syncControlBusyUi();
    try {
      await api('/api/safety/stop', {
        method: 'POST',
        body: JSON.stringify({reason: 'dashboard emergency stop'}),
        _timeoutMs: 5000,
      });
    } catch (error) {
      toast(error.message, true);
    } finally {
      bumpStatusMutationSeq();
      // Never infer the new state from the click or a successful POST.
      try {
        const status = await fetchStatusSnapshot({ background: true, timeoutMs: 4000, allowDuringMutation: true });
        safetyStopInFlight = false;
        updateSafetyPendingFlag();
        if (status) renderStatus(status);
        syncControlBusyUi();
      } catch (error) {
        safetyStopInFlight = false;
        updateSafetyPendingFlag();
        renderSafetyButton({});
        syncControlBusyUi();
        toast(error.message, true);
      }
    }
    return;
  }

  if (safetyRequestPending || isControlBusy() || controlReadinessReason) return;
  if (Date.now() - safetyStatusReceivedAt > 3000) {
    renderSafetyButton({});
    try {
      const fresh = await fetchStatusSnapshot({ timeoutMs: 4000 });
      if (fresh) renderStatus(fresh);
      toast('安全状态已过期，已重新同步当前状态，请确认后再操作');
    } catch (error) {
      toast(error.message, true);
    }
    return;
  }
  const resumeStopSeq = clientSafetyStopSeq;
  const resumeController = typeof AbortController === 'function' ? new AbortController() : null;
  if (activeSafetyResumeAbort) {
    try { activeSafetyResumeAbort.abort(); } catch (_) {}
  }
  activeSafetyResumeAbort = resumeController;
  safetyResumeInFlight = true;
  updateSafetyPendingFlag();
  beginControlMutation();
  bumpStatusMutationSeq();
  syncControlBusyUi();
  try {
    const resumeBody = {reason: 'dashboard safety resume'};
    if (typeof latestSafetyGeneration === 'number') {
      resumeBody.safety_generation = latestSafetyGeneration;
    }
    await api('/api/safety/resume', {
      method: 'POST',
      body: JSON.stringify(resumeBody),
      _timeoutMs: 5000,
      ...(resumeController ? {signal: resumeController.signal} : {}),
    });
  } catch (error) {
    if (!(resumeController?.signal?.aborted || resumeStopSeq !== clientSafetyStopSeq || safetyStopInFlight)) {
      toast(error.message, true);
    }
  } finally {
    if (activeSafetyResumeAbort === resumeController) {
      activeSafetyResumeAbort = null;
    }
    if (safetyStopInFlight || resumeStopSeq !== clientSafetyStopSeq || resumeController?.signal?.aborted) {
      // An emergency stop preempted this resume; let the stop request settle final status.
      safetyResumeInFlight = false;
      updateSafetyPendingFlag();
      endControlMutation();
      bumpStatusMutationSeq();
      syncControlBusyUi();
    } else {
      bumpStatusMutationSeq();
      try {
        const status = await fetchStatusSnapshot({ background: true, timeoutMs: 4000, allowDuringMutation: true });
        safetyResumeInFlight = false;
        updateSafetyPendingFlag();
        endControlMutation();
        if (!safetyStopInFlight && resumeStopSeq === clientSafetyStopSeq && status) {
          renderStatus(status);
        }
        syncControlBusyUi();
      } catch (error) {
        safetyResumeInFlight = false;
        updateSafetyPendingFlag();
        endControlMutation();
        if (!safetyStopInFlight && resumeStopSeq === clientSafetyStopSeq) {
          renderSafetyButton({});
          toast(error.message, true);
        }
        syncControlBusyUi();
      }
    }
  }
}

export function renderGlobalBlockers(blockers) {
  const banner = $('#globalBlockerBanner');
  if (!banner) {
    globalThis.TeleopAlerts?.syncBlockers?.(blockers);
    return;
  }
  if (!blockers || typeof blockers !== 'object') {
    banner.hidden = true;
    globalThis.TeleopAlerts?.syncBlockers?.(null);
    return;
  }
  const state = String(blockers.state || 'ready');
  const items = Array.isArray(blockers.items) ? blockers.items : [];
  if (state === 'ready' && items.length === 0) {
    banner.hidden = true;
    globalThis.TeleopAlerts?.syncBlockers?.(blockers);
    return;
  }
  banner.hidden = false;
  banner.className = state === 'blocked'
    ? 'global-blocker-banner blocked'
    : state === 'warning'
      ? 'global-blocker-banner warning'
      : 'global-blocker-banner';
  const badgeEl = $('#globalBlockerBadge');
  if (badgeEl) {
    badgeEl.textContent = state === 'blocked' ? '阻塞' : state === 'warning' ? '告警' : '提示';
    badgeEl.hidden = false;
  }
  setText('#globalBlockerHeadline', blockers.headline || '系统就绪');
  const detailsEl = $('#globalBlockerDetails');
  if (detailsEl) {
    const visible = items.filter((item) => item && item.detail).slice(0, 4);
    const detailsKey = JSON.stringify(visible.map((item) => [
      item.severity === 'blocked' ? 'blocked' : item.severity === 'warning' ? 'warning' : 'info',
      String(item.title || '系统提示'),
      String(item.detail || ''),
    ]));
    if (!detailsEl.dataset || detailsEl.dataset.renderKey !== detailsKey) {
      if (typeof document?.createElement === 'function' && typeof detailsEl.replaceChildren === 'function') {
        detailsEl.replaceChildren(...visible.map((item) => {
          const row = document.createElement('div');
          const sev = item.severity === 'blocked' ? 'blocked' : item.severity === 'warning' ? 'warning' : 'info';
          row.className = `global-blocker-item ${sev}`;
          const dot = document.createElement('i');
          dot.className = 'global-blocker-item-dot';
          const text = document.createElement('span');
          text.textContent = `${item.title || '系统提示'} · ${item.detail}`;
          row.append(dot, text);
          return row;
        }));
      } else {
        detailsEl.textContent = visible.map((item) => `${item.title} · ${item.detail}`).join('；');
      }
      if (detailsEl.dataset) detailsEl.dataset.renderKey = detailsKey;
    }
  }
  const actionsWrap = $('#globalBlockerActions');
  const logsBtn = $('#globalBlockerLogsBtn');
  if (logsBtn) {
    logsBtn.hidden = state === 'ready';
    if (logsBtn.dataset && !logsBtn.dataset.bound && typeof logsBtn.addEventListener === 'function') {
      logsBtn.dataset.bound = '1';
      logsBtn.addEventListener('click', () => {
        window.location.hash = '#logs';
        window.TeleopDiagnosticLogs?.panel?.refresh?.();
      });
    }
  }
  if (actionsWrap && typeof document?.createElement === 'function' && typeof actionsWrap.replaceChildren === 'function') {
    const primaryActions = [];
    const seenIds = new Set();
    for (const item of items) {
      if (!item || (item.severity !== 'blocked' && item.severity !== 'warning')) continue;
      for (const act of (Array.isArray(item.actions) ? item.actions : [])) {
        if (!act || !act.id || !act.label || act.id === 'open_logs' || seenIds.has(act.id)) continue;
        seenIds.add(act.id);
        primaryActions.push(act);
        if (primaryActions.length >= 2) break;
      }
      if (primaryActions.length >= 2) break;
    }
    const actionsKey = JSON.stringify(primaryActions.map((act) => [
      String(act.id),
      String(act.label),
      Boolean(act.primary),
    ])) + `|logs:${logsBtn ? String(!logsBtn.hidden) : 'none'}`;
    if (!actionsWrap.dataset || actionsWrap.dataset.renderKey !== actionsKey) {
      const buttons = primaryActions.map((act) => {
        const btn = document.createElement('button');
        btn.type = 'button';
        btn.className = act.primary ? 'global-blocker-action primary' : 'global-blocker-action';
        btn.dataset.actionId = String(act.id);
        btn.textContent = String(act.label);
        btn.disabled = !NON_MUTATING_ACTION_IDS.has(String(act.id)) && isControlBusy();
        btn.addEventListener('click', () => { void executeBlockerAction(String(act.id)); });
        return btn;
      });
      if (logsBtn) buttons.push(logsBtn);
      actionsWrap.replaceChildren(...buttons);
      if (actionsWrap.dataset) actionsWrap.dataset.renderKey = actionsKey;
    } else {
      syncBlockerActionDisabled();
    }
  }
  globalThis.TeleopAlerts?.setActionHandler?.(executeBlockerAction);
  globalThis.TeleopAlerts?.syncBlockers?.(blockers);
  syncBlockerActionDisabled();
}

export function renderPerformanceMonitor(perf) {
  const panel = $('#perfMonitorPanel');
  if (!panel) return;
  if (!perf || typeof perf !== 'object') return;
  const bottleneck = perf.bottleneck || {};
  const bState = String(bottleneck.state || 'ok');
  const bSource = String(bottleneck.source || 'none');
  const badge = $('#perfBottleneckBadge');
  if (badge) {
    badge.textContent = bottleneck.label || (bState === 'ok' ? '正常' : '告警');
    badge.className = 'tag pipeline-badge ' + (bState === 'bottleneck' ? 'bad' : bState === 'warning' ? 'warn' : 'good');
  }
  const diag = $('#perfBottleneckDiagnosis');
  if (diag) {
    diag.className = 'pipeline-diagnosis ' + (bState === 'bottleneck' ? 'bad' : bState === 'warning' ? 'warn' : '');
  }
  setText('#perfBottleneckText', bottleneck.headline || '控制、回调、编码与写盘耗时均在预算内');

  const psi = perf.psi || {};
  const cpu = perf.cpu || {};
  const ctrl = perf.control || {};
  const cb = perf.callbacks || {};
  const media = perf.media || {};
  const rec = perf.recording || {};
  const tones = perf.tones || {};

  const setCellTone = (selector, tone, sourceKey) => {
    const el = $(selector);
    if (!el) return;
    let cls = 'perf-cell' + (tone ? ' ' + tone : '');
    if (bSource === sourceKey && bState !== 'ok') {
      cls += bState === 'bottleneck' ? ' culprit-bad' : ' culprit-warn';
    }
    el.className = cls;
  };

  const peakPct = Number(cpu.peak_pct || 0);
  const cpuPsi = Number(psi.cpu_some_avg10 || 0);
  const memPsi = Number(psi.memory_some_avg10 || 0);
  setText(
    '#perfCpuPeak',
    cpu.sampled ? `CPU ${cpu.peak_core ?? '-'} · ${peakPct.toFixed(1)}%` : (cpu.core_count ? `${cpu.core_count} 核采样中` : '--')
  );
  setText(
    '#perfCpuMeta',
    psi.available
      ? `均值 ${Number(cpu.avg_pct || 0).toFixed(1)}% · PSI cpu ${cpuPsi.toFixed(1)}% / mem ${memPsi.toFixed(1)}%`
      : `均值 ${Number(cpu.avg_pct || 0).toFixed(1)}% · PSI 未开启`
  );
  setCellTone('#perfCellCpu', tones.cpu ?? (!cpu.sampled ? 'idle' : ''), 'cpu_core');

  const ctrlLast = Number(ctrl.last_ms || 0);
  const ctrlMax = Number(ctrl.max_ms || 0);
  const ctrlSlow = Number(ctrl.slow_count || 0);
  const ctrlContention = Number(ctrl.contention_count || 0);
  setText('#perfControlMs', Number(ctrl.samples || 0) > 0 ? `${ctrlLast.toFixed(2)} ms` : '0.00 ms');
  setText('#perfControlMeta', `峰值 ${ctrlMax.toFixed(1)} ms · 慢帧 ${ctrlSlow} · 锁竞争 ${ctrlContention}`);
  setCellTone('#perfCellControl', tones.control || '', 'control');

  const cbMax = Number(cb.max_ms || 0);
  const cbSlow = Number(cb.slow_count || 0);
  setText('#perfCallbackMs', `峰值 ${cbMax.toFixed(1)} ms`);
  setText('#perfCallbackMeta', cb.latest_slow_name ? `慢回调 ${cbSlow} · ${cb.latest_slow_name}` : `慢回调 ${cbSlow} · 无阻塞`);
  setCellTone('#perfCellCallback', tones.callback || '', 'callback');

  const encMs = Number(media.encode_ms || 0);
  const p99Ms = Number(media.send_p99_ms || 0);
  setText('#perfEncodeMs', media.active ? `${encMs.toFixed(1)} / ${p99Ms.toFixed(1)} ms` : '未推流');
  setText(
    '#perfEncodeMeta',
    media.active
      ? `后端 ${media.backend || '--'} · 覆盖 ${media.overwritten || 0} · 跳帧 ${media.skipped || 0}`
      : '头显视频流未激活'
  );
  setCellTone('#perfCellEncode', tones.encode ?? (!media.active ? 'idle' : ''), 'encode');

  const ioPsi = Number(psi.io_some_avg10 || 0);
  const qPct = Number(rec.queue_pct || 0);
  const dropped = Number(rec.dropped || 0);
  const recentDropped = Number(rec.recent_dropped ?? 0);
  setText('#perfIoPressure', `IO ${ioPsi.toFixed(1)}% · 队列 ${qPct.toFixed(1)}%`);
  setText(
    '#perfIoMeta',
    `iowait ${Number(cpu.peak_iowait_pct || 0).toFixed(1)}% · 近10s丢帧 ${recentDropped} / 累计 ${dropped}${rec.export_state ? ' · 导出 ' + rec.export_state : ''}`
  );
  setCellTone('#perfCellIo', tones.disk_io || '', 'disk_io');
}

export function renderStatus(data, { authoritativeSession = false } = {}) {
  const incomingSessionId = typeof data?.active_blockers?.session_id === 'string'
    ? data.active_blockers.session_id.trim()
    : '';
  const rawStartedAt = data?.active_blockers?.session_started_at ?? data?.session_started_at;
  const incomingStartedAt = (typeof rawStartedAt === 'number' && Number.isFinite(rawStartedAt))
    ? rawStartedAt
    : null;
  if (authoritativeSession && incomingSessionId) {
    retiredSafetySessions.delete(incomingSessionId);
  }
  if (!authoritativeSession && incomingSessionId && retiredSafetySessions.has(incomingSessionId)) {
    // Drop late out-of-order /api/status responses from an older retired middleware session.
    return;
  }
  if (incomingSessionId && incomingSessionId !== latestSafetySessionId) {
    if (
      !authoritativeSession
      && incomingStartedAt !== null
      && latestSafetySessionStartedAt !== null
      && incomingStartedAt < latestSafetySessionStartedAt
    ) {
      // Drop older snapshot directly without retiring the live session.
      return;
    }
    if (latestSafetySessionId) {
      retiredSafetySessions.add(latestSafetySessionId);
      if (retiredSafetySessions.size > 32) {
        const oldest = retiredSafetySessions.values().next().value;
        if (oldest) retiredSafetySessions.delete(oldest);
      }
    }
    latestSafetySessionId = incomingSessionId;
    latestSafetySessionStartedAt = incomingStartedAt;
    latestSafetyGeneration = typeof data?.safety_generation === 'number' ? data.safety_generation : null;
    setSafetyGeneration(latestSafetyGeneration);
  } else {
    if (incomingStartedAt !== null && (authoritativeSession || latestSafetySessionStartedAt === null)) {
      latestSafetySessionStartedAt = incomingStartedAt;
    }
    if (typeof data?.safety_generation === 'number') {
      if (!authoritativeSession && typeof latestSafetyGeneration === 'number' && data.safety_generation < latestSafetyGeneration) {
        // Drop out-of-order status snapshots from an older safety generation in the same session.
        return;
      }
      latestSafetyGeneration = data.safety_generation;
      setSafetyGeneration(latestSafetyGeneration);
    }
  }
  if (incomingSessionId) {
    if (authoritativeSession) {
      globalThis.TeleopAlerts?.setSessionId?.(incomingSessionId, {
        authoritative: true,
        startedAt: incomingStartedAt,
      });
    }
    globalThis.TeleopDiagnosticLogs?.panel?.notifySessionId?.(incomingSessionId);
  }
  renderGlobalBlockers(data.active_blockers);
  renderPerformanceMonitor(data.performance);
  renderControlRuntime(data.control_runtime);
  const ros=data.ros||{}, vr=data.vr||{}, cam=data.camera||{};
  latestRosSnapshot = ros;
  const domain = ros.domain_id ?? config?.ros?.domain_id ?? 0;
  setState('#rosState',ros.state);
  setText('#rosMeta',`${(ros.subscriptions||[]).length} 个订阅 · ${ros.messages||0} 条消息 · Domain ${domain}`);
  renderCommandMux(ros);
  renderControlPipeline(ros);
  renderIntervention(ros.ownership, (data.recording?.status||data.recording)?.corrections);
  renderSafetyButton(ros, data.replay?.requires_reset && data.safety_stop_active === false, data.startup_readiness);
  setState('#vrState', vr.state);
  setText('#vrMeta',vr.timeout ? '位姿流已超时' : `v${vr.protocol_version||'--'} · ${vr.received||0} 包`);
  renderCameraStatus(cam,ros.topic_health||{});
  setState('#cameraState', cam.state);
  const camHealth=ros.topic_health?.[cam.topic];
  const camFull=cam.error || (cam.state === 'disabled' ? '未开启头显视频投射' : cameraMonitorSummary(cam,camHealth));
  const camShort=cam.error || (cam.state === 'disabled' ? '未开启头显视频投射' : cameraMonitorShortSummary(cam,camHealth));
  const camMetaEl=$('#cameraMeta');
  if(camMetaEl){
    camMetaEl.textContent=camShort;
    camMetaEl.title=camFull;
  }
  const camDetailEl=$('#cameraMetaDetail');
  const camToggleEl=$('#cameraMetaToggle');
  if(camDetailEl)camDetailEl.textContent=camFull;
  if(camToggleEl){
    const hasExtra=Boolean(camFull && camFull !== camShort);
    camToggleEl.hidden=!hasExtra;
    if(!hasExtra && camDetailEl){
      camDetailEl.hidden=true;
      camToggleEl.textContent='详情';
      camToggleEl.setAttribute?.('aria-expanded','false');
    }
    if(camToggleEl.dataset && !camToggleEl.dataset.bound && typeof camToggleEl.addEventListener === 'function'){
      camToggleEl.dataset.bound='1';
      camToggleEl.addEventListener('click',()=>{
        if(!camDetailEl)return;
        const expanded=camDetailEl.hidden;
        camDetailEl.hidden=!expanded;
        camToggleEl.textContent=expanded?'收起':'详情';
        camToggleEl.setAttribute?.('aria-expanded',String(expanded));
      });
    }
  }
  setText('#wsClients',data.websocket_clients||0);
  const recording=data.recording||{};
  const storage=data.storage||recording.storage||null;
  const isRecording=Boolean(recording.recording);
  const diskBlocked=Boolean(storage && storage.can_record === false);
  setLatestRecordingActive(isRecording);
  if($('#recordingBadge')) {
    $('#recordingBadge').className = isRecording ? 'recording-badge active' : 'recording-badge';
    $('#recordingBadgeText').textContent = isRecording ? `正在录制 (${recording.messages||0} 条)` : '未录制';
  }
  if($('#startRecordingBtn')) {
    $('#startRecordingBtn').disabled = isRecording || diskBlocked;
    $('#startRecordingBtn').title = diskBlocked ? (storage.reason || '磁盘可用空间不足，已拦截录制') : '';
  }
  if($('#stopRecordingBtn')) $('#stopRecordingBtn').disabled = !isRecording;
  if ($('#topicRecordingFormat')) $('#topicRecordingFormat').disabled = isRecording;
  syncConfigActionButtons();
  if($('#recordingMeta')) {
    let diskSuffix = '';
    if (storage && storage.available && storage.disk) {
      const freeLabel = `${Number(storage.disk.free_gb || 0).toFixed(1)} GB (${Number(storage.disk.free_pct || 0).toFixed(0)}%)`;
      if (diskBlocked) {
        diskSuffix = ` · ⛔ 磁盘空间不足：剩余 ${freeLabel}（已拦截录制）`;
      } else if (storage.level === 'warning') {
        diskSuffix = ` · ⚠️ 磁盘剩余偏低：${freeLabel}`;
      } else {
        diskSuffix = ` · 磁盘剩余 ${freeLabel}`;
      }
    }
    $('#recordingMeta').textContent = (isRecording
      ? `正在录制：已写入 ${recording.messages||0} 条消息到 ${recording.path||''}`
      : `未录制 · 保存目录：${config?.ros?.recording?.directory || 'runtime/topic_recordings'}`) + diskSuffix;
  }
  const recPayload = recording.status || recording;
  renderRecordingExport(recPayload);
  if (typeof window !== "undefined") window.platformRecordingStatus?.(recPayload);
  const nextDatasetSyncKey = `${Boolean(recPayload.recording)}|${String(recPayload.export_state || '')}|${String(recPayload.path || recPayload.active_file || '')}`;
  if (lastDatasetSyncKey !== null && nextDatasetSyncKey !== lastDatasetSyncKey && datasetPageVisible()) {
    loadDatasets({ queueIfBusy: true }).catch(() => {});
  }
  lastDatasetSyncKey = nextDatasetSyncKey;
  setText('#vrPeer',vr.peer ? `${vr.peer[0]}:${vr.peer[1]}` : 'VR 未连接');
  for (const name of ['Head','Left','Right']) {
    const indicator=$('#track'+name);
    if(indicator)indicator.className = vr.tracking?.[name.toLowerCase()] ? 'online' : 'offline';
  }
  if (ros.topic_health) {
    setLatestTopicHealth(ros.topic_health);
    const commandInfo=latestPipelineActionRate===null?messageState(ros.topic_health['/action/joint_states']):
      latestPipelineActionRate>=80?['正常',`${latestPipelineActionRate.toFixed(1)} Hz`,'running']:
      ['偏低',`${latestPipelineActionRate.toFixed(1)} Hz`,'warning'];
    const feedbackInfo=messageState(ros.topic_health['/observation/joint_states']);
    setState('#jointCommandState',commandInfo[0]);
    setText('#jointCommandMeta',commandInfo[1]+' · /action/joint_states');
    setState('#jointFeedbackState',feedbackInfo[0]);
    setText('#jointFeedbackMeta',feedbackInfo[1]+' · /observation/joint_states');
    updateReadinessBanner(data);
    if (window.location.hash === '#topics' || (!window.location.hash && $('#topics')?.classList.contains('active'))) {
      renderStandardTopics();
      renderRecordingRules();
    }
  }
  const replay = data.replay || {};
  const isReplaying = replay.state === 'playing' || replay.state === 'paused';
  const replayNeedsReset = Boolean(replay.requires_reset);
  const replayHomeAvailable = replay.home_available ?? replayNeedsReset;
  const replayPanel = $('#replayControlPanel');
  if (replayPanel) {
    if (isReplaying || replayHomeAvailable) {
      replayPanel.classList.remove('hidden');
      if ($('#replayStatusBadge')) {
        $('#replayStatusBadge').className = replay.state === 'playing' ? 'recording-badge active' : 'recording-badge';
        const replayLabels = {
          playing: '正在重放', paused: '已暂停', error: '重放异常',
          stopped: '重放已停止', completed: '重放完成', idle: '已恢复遥操作',
        };
        $('#replayStatusText').textContent = (replay.state === 'playing' && replay.aligning)
          ? '对齐起始位姿…'
          : (replayLabels[replay.state] || '');
      }
      if ($('#replayFileName')) $('#replayFileName').textContent = replay.filename || '';
      if ($('#pauseResumeReplayBtn')) {
        $('#pauseResumeReplayBtn').textContent = replay.state === 'paused' ? '▶️ 继续' : '⏸️ 暂停';
        $('#pauseResumeReplayBtn').disabled = !isReplaying;
      }
      if ($('#stopReplayBtn')) $('#stopReplayBtn').disabled = !isReplaying;
      const home = $('#replayHomeBtn');
      if (home) {
        home.hidden = !replayHomeAvailable;
        home.disabled = isReplaying || Boolean(data.safety_stop_active) || home.dataset.pending === 'true';
      }
      const homeHint = $('#replayHomeHint');
      if (homeHint) {
        homeHint.hidden = !replayHomeAvailable || !data.safety_stop_active;
      }
      if ($('#replayProgressBar')) $('#replayProgressBar').style.width = `${replay.progress || 0}%`;
      $('#replayProgress')?.setAttribute('aria-valuenow', replay.progress || 0);
      if ($('#replayProgressText')) $('#replayProgressText').textContent = `${(replay.progress || 0).toFixed(1)}%`;
      if ($('#replayTimeText')) $('#replayTimeText').textContent = `${(replay.current_time_sec || 0).toFixed(1)}s / ${(replay.duration_sec || 0).toFixed(1)}s`;
      if ($('#replayMsgText')) $('#replayMsgText').textContent = `${(replay.current_message || 0).toLocaleString()} / ${(replay.total_messages || 0).toLocaleString()}`;
      const speedSelect = $('#replaySpeedSelect');
      if (speedSelect) {
        const speed = Number(replay.speed) || 1;
        speedSelect.querySelector('[data-custom-speed]')?.remove();
        let option = Array.from(speedSelect.options).find(item => Number(item.value) === speed);
        if (!option) {
          option = new Option(`${speed}x`, String(speed));
          option.dataset.customSpeed = '';
          speedSelect.add(option);
        }
        speedSelect.value = option.value;
        speedSelect.disabled = !isReplaying;
      }
      if ($('#replayLoopToggle')) {
        $('#replayLoopToggle').checked = Boolean(replay.loop);
        $('#replayLoopToggle').disabled = !isReplaying;
      }
    } else {
      replayPanel.classList.add('hidden');
    }
  }
}

export function protocolLabel(version) {
  return version===1 ? '协议 v1 · 不含手柄输入' : `协议 v${version||'--'}`;
}

export function renderController(side,input) {
  const held=input.held||[];
  const clamp=value=>Math.max(0,Math.min(1,Number(value)||0));
  const number=value=>(Number(value)||0).toFixed(3);
  const axis=value=>(value||[0,0]).map(number).join(', ');
  if(!$(`#${side}Held`))return;
  for(const name of ['Trigger','Grip']) {
    const value=clamp(input[name.toLowerCase()]);
    $(`#${side}${name}`).style.width=`${value*100}%`;
    $(`#${side}${name}Value`).textContent=number(value);
  }
  $(`#${side}PrimaryAxis`).textContent=axis(input.primary_axis);
  $(`#${side}SecondaryAxis`).textContent=axis(input.secondary_axis);
}

export function renderVrPose(pose) {
  const tracking=pose.tracking||{};
  for(const name of ['Head','Left','Right']) {
    const indicator=$('#track'+name);
    if(indicator)indicator.className=tracking[name.toLowerCase()]?'online':'offline';
  }
}

export function queueVrPose(pose) {
  pendingVrPose=pose;
  if(vrPoseFramePending)return;
  vrPoseFramePending=true;
  requestAnimationFrame(()=>{
    vrPoseFramePending=false;
    if(pendingVrPose)renderVrPose(pendingVrPose);
    pendingVrPose=null;
  });
}

export function renderTeleopStatus(event) {
  try {
    const value=JSON.parse(event.payload?.data||'{}');
    const names={hold:'保持',base_waist:'底盘 + 腰部',arms_grippers:'双臂 + 夹爪',both:'全部并发',homing:'双臂 + 腰部回零'};
    const external=value.backend==='generic'||value.backend==='v23'||value.backend==='motion';
    const solver=value.generic_controller||{};
    const controlSource=String(value.control_source||'vr').toLowerCase();
    const healthy=value.backend==='motion'
      ?Boolean(solver.solver_fresh||value.feedback_fresh)
      :Boolean(solver.solver_fresh&&(solver.cpp_full_body||solver.command_fresh));
    const standby=external&&!healthy&&controlSource!=='vr';
    const backendState=external?(healthy?'运动学正常':standby?'运动学待机':'运动学未响应'):'运动学正常';
    const modeName=value.mode==='ik_rearming'
      ?(solver.rearm_state==='wait_release'?'请松开右 Grip':(healthy?'保持':'等待运动学就绪'))
      :(names[value.mode]||value.mode);
    setText('#teleopMode',value.enabled?modeName:'已停用');
    setText('#teleopBackend',backendState);
    setText('#teleopLeft',value.left_clutch?'已离合':'保持');
    setText('#teleopRight',value.right_clutch?'已离合':'保持');
    setText('#teleopFeedback',value.feedback_fresh?'正常':'超时');
  } catch(_) {}
}

export function isPageVisible() {
  if (typeof document === 'undefined') return true;
  if (document.hidden === true) return false;
  if (typeof document.visibilityState === 'string' && document.visibilityState !== 'visible') return false;
  return true;
}

export async function refreshStatus({ background = false } = {}) {
  try {
    const status = await fetchStatusSnapshot({ background, timeoutMs: 4000 });
    if (status) renderStatus(status);
    return status;
  } catch (_) {
    renderSafetyButton({});
  }
}

export function updateStatusPolling({ immediate = false } = {}) {
  if (statusPollTimer !== null) {
    clearInterval(statusPollTimer);
    statusPollTimer = null;
  }
  if (!isPageVisible()) return;
  if (immediate) refreshStatus({ background: true });
  if (wsConnected) return;
  statusPollTimer = setInterval(() => {
    if (!wsConnected && isPageVisible()) refreshStatus({ background: true });
  }, STATUS_FALLBACK_POLL_MS);
}

export function connectWebSocket() {
  if (wsReconnectTimer !== null) {
    clearTimeout(wsReconnectTimer);
    wsReconnectTimer = null;
  }
  const prevWs = ws;
  if (prevWs) {
    try {
      prevWs.onopen = null;
      prevWs.onmessage = null;
      prevWs.onerror = null;
      prevWs.onclose = null;
      if (prevWs.readyState === 0 || prevWs.readyState === 1) {
        prevWs.close();
      }
    } catch (_) {}
  }
  setWsConnected(false);
  const scheme=location.protocol==='https:'?'wss':'ws';
  const socket = new WebSocket(`${scheme}://${location.host}/ws`);
  setWs(socket);
  socket.onopen=()=>{
    if (ws !== socket) return;
    bumpStatusMutationSeq();
    setWsConnected(true);
    $('#connectionDot').className='online';
    $('#connectionText').textContent='网页已连接中间件';
    updateStatusPolling();
    if (simulationViewerState.enabled && socket.readyState === 1) {
      try {
        socket.send(JSON.stringify({type:'simulation_viewer',data:{enabled:true,render_mode:simulationViewerState.render_mode}}));
      } catch (_) {}
    }
  };
  socket.onmessage=event=>{
    if (ws !== socket) return;
    try {
      const value=JSON.parse(event.data);
      if(value.type==='simulation_frame') {
        simulationFrameListeners.forEach(listener => { try { listener(value); } catch (_) {} });
        return;
      }
      if(value.type==='simulation_viewer_ack') return;
      if(value.kind==='connected') {
        const connStatus = value.payload || value.status;
        const connSessionId = typeof connStatus?.active_blockers?.session_id === 'string'
          ? connStatus.active_blockers.session_id.trim()
          : '';
        if (connSessionId) retiredSafetySessions.delete(connSessionId);
        renderStatus(connStatus, { authoritativeSession: true });
      }
      else if(value.kind==='status'){if(isPageVisible())renderStatus(value.payload);}
      else if(value.kind==='vr_pose')queueVrPose(value.payload||{});
      else if(value.kind==='ros_message'&&value.topic==='/status/teleop')renderTeleopStatus(value);
      else if(value.kind==='ros_message'&&value.topic==='/action/joint_states')updateJointMonitor(value,'command');
      else if(value.kind==='ros_message'&&value.topic==='/observation/joint_states')updateJointMonitor(value,'feedback');
      else if(value.kind==='control_source'){
        if(value.payload?.source)syncControlSourceState(value.payload.source,{forceInput:true});
        void refreshStatus({ background: true });
      }
      else if(String(value.kind||'').startsWith('replay_') || value.kind==='safety_resume' || value.kind==='safety_stop') {
        void refreshStatus({ background: true });
        if(value.payload?.message) toast(value.payload.message, value.kind==='replay_error');
      }
      else if(value.kind==='recording_marked' || value.kind==='recording_mark_error') {
        if(value.payload?.message) toast(value.payload.message, value.kind==='recording_mark_error');
        if(datasetPageVisible()) loadDatasets({ queueIfBusy: true }).catch(()=>{});
      }
      else if(value.kind==='recording_started' || value.kind==='recording_stopped' || value.kind==='recording_status') {
        if(datasetPageVisible()) loadDatasets({ queueIfBusy: true }).catch(()=>{});
      }
      else if(value.kind==='recording_error') {
        const errMsg = value.payload?.reason || value.payload?.error || value.payload?.message || '录制异常停止';
        toast(errMsg, true);
        void refreshStatus({ background: true });
        if(datasetPageVisible()) loadDatasets({ queueIfBusy: true }).catch(()=>{});
      }
      else if(value.kind==='storage_alert') {
        const level = String(value.payload?.level || '').toLowerCase();
        const alertMsg = value.payload?.reason || value.payload?.message;
        if (alertMsg) toast(alertMsg, level === 'critical' || level === 'emergency' || level === 'block' || level === 'error');
        void refreshStatus({ background: true });
      }
    } catch (_) {}
  };
  socket.onerror=()=>{
    if (ws !== socket) return;
    simulationFrameListeners.forEach(listener => { try { listener({type:'simulation_ws_error'}); } catch (_) {} });
  };
  socket.onclose=()=>{
    if (ws !== socket) return;
    setWsConnected(false);
    renderSafetyButton({});
    $('#connectionDot').className='offline';
    $('#connectionText').textContent='连接断开，正在重试';
    updateStatusPolling();
    if (wsReconnectTimer !== null) clearTimeout(wsReconnectTimer);
    wsReconnectTimer = setTimeout(() => {
      wsReconnectTimer = null;
      connectWebSocket();
    }, 1500);
  };
}
