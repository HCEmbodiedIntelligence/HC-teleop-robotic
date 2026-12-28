// Shared application state, constants, reactive signals, and lightweight DOM helpers.
import { signal } from './signals.js';

export const DEFAULT_TOPIC_DESCRIPTIONS={
  "/status/hardware/ready": "硬件就绪信号，供控制器判断是否允许下发命令",
  "/status/teleop": "遥操作状态，包括离合、反馈有效性及控制状态",
  "/tf": "各坐标系之间的动态变换，用于位姿转换与回放",
  "/clock": "仿真时钟，用于区分仿真时间与实际录制时间",
  "/vrdata": "原始头显和双手位姿、按键、跟踪状态及 VR 时间戳",
  "/observation/base/pose": "底盘实际位置与朝向，用于轨迹和移动距离分析",
  "/action/base/velocity": "底盘命令的结构化速度：前向、横向及偏航角速度",
  "/observation/headset/pose": "头显在 VR 跟踪坐标系中的位姿，不是机器人头部反馈",
  "/action/base/command": "最终底盘速度命令，顺序为偏航、前向、横向",
  "/observation/joint_states": "机器人整机关节反馈",
  "/action/joint_states": "最终下发给机器人的整机关节目标",
  "/control/solver/joint_targets": "逆解控制器输出的关节目标，尚未经过最终命令仲裁",
  "/control/solver/ee_targets": "发送到求解器任务坐标系的末端目标位姿",
  "/action/ee_poses": "双臂末端目标位姿，顺序为右臂、左臂",
  "/observation/ee_poses": "本地模型计算的双臂末端反馈位姿，顺序为右臂、左臂",
  "/observation/left_arm/joint_states": "左机械臂实际关节反馈，按关节名称排列",
  "/action/left_arm/joint_states": "左机械臂最终下发的关节目标，按关节名称排列",
  "/observation/left_arm/ee_pose": "左臂末端反馈位姿，由控制节点本地模型计算",
  "/action/left_arm/ee_pose": "左臂末端目标位姿，与末端反馈使用相同参考坐标系",
  "/action/left_hand/joint_states": "左手夹爪或灵巧手的关节控制目标",
  "/observation/right_arm/joint_states": "右机械臂实际关节反馈，按关节名称排列",
  "/action/right_arm/joint_states": "右机械臂最终下发的关节目标，按关节名称排列",
  "/observation/right_arm/ee_pose": "右臂末端反馈位姿，由控制节点本地模型计算",
  "/action/right_arm/ee_pose": "右臂末端目标位姿，与末端反馈使用相同参考坐标系",
  "/action/right_hand/joint_states": "右手夹爪或灵巧手的关节控制目标",
  "/observation/waist/joint_states": "腰部实际关节反馈，X1 对应 leg_1、leg_2、zhi",
  "/action/waist/joint_states": "腰部最终关节控制目标，X1 对应 leg_1、leg_2、zhi",
  "/observation/cameras/head/color/compressed": "头部相机彩色图像压缩流，用于观察与录制",
  "/observation/cameras/head/depth/compressed": "头部相机深度图像压缩流，用于观察与录制",
  "/observation/cameras/overhead/color/compressed": "俯视相机彩色图像压缩流，用于观察与录制",
  "/observation/cameras/overhead/depth/compressed": "俯视相机深度图像压缩流，用于观察与录制",
  "/observation/cameras/d405_left/color/compressed": "左侧 D405相机彩色图像压缩流，用于观察与录制",
  "/observation/cameras/d405_left/depth/compressed": "左侧 D405相机深度图像压缩流，用于观察与录制",
  "/observation/cameras/d405_right/color/compressed": "右侧 D405相机彩色图像压缩流，用于观察与录制",
  "/observation/cameras/d405_right/depth/compressed": "右侧 D405相机深度图像压缩流，用于观察与录制",
  "/cameras/eye/color": "Isaac 头部相机原始彩色图像，用于头显投射与录制",
  "/cameras/Bfront/color": "Bfront 相机原始彩色图像",
  "/cameras/stereo/color/compressed": "双目相机拼接彩色压缩图像，用于双目观察与录制"
};
export const $ = (selector, root=document) => typeof root?.querySelector === 'function' ? root.querySelector(selector) : null;
export const $$ = (selector, root=document) => typeof root?.querySelectorAll === 'function' ? [...root.querySelectorAll(selector)] : [];
export let config = null;
export let profilesData = {active:'', profiles:[], standard_topics:{}};
export let ws = null;
export let wsConnected = false;
export const titles = {overview:'状态监控', topics:'话题录制', datasets:'数据集管理', uploads:'上传管理', logs:'运行日志', config:'系统配置'};
export let discoveredTopics = [];
export let latestTopicHealth = {};
export const standardTopicStandards = {
  vr_frame: { target_hz: 60, min_hz: 20 },
  joint_state: { target_hz: 100, min_hz: 20 },
  joint_target: { target_hz: 100, min_hz: 20 },
  joint_command: { target_hz: 100, min_hz: 20 },
  ee_target: { target_hz: 60, min_hz: 20 },
  ee_visual_target: { target_hz: 60, min_hz: 20 },
  ee_actual: { target_hz: 60, min_hz: 20 },
  solver_state: { target_hz: 100, min_hz: 20 },
  base_move: { target_hz: 60, min_hz: 10 },
};
export const standardTopicTypes = {
  vr_frame: 'std_msgs/msg/String',
  joint_state:'sensor_msgs/msg/JointState', joint_target:'sensor_msgs/msg/JointState',
  joint_command:'sensor_msgs/msg/JointState', ee_target:'geometry_msgs/msg/PoseArray',
  ee_visual_target:'geometry_msgs/msg/PoseArray', ee_actual:'geometry_msgs/msg/PoseArray',
  solver_state:'sensor_msgs/msg/JointState', base_move:'std_msgs/msg/Float64MultiArray',
};

export const STANDARD_ROS_TYPES = [
  'sensor_msgs/msg/JointState',
  'sensor_msgs/msg/Joy',
  'sensor_msgs/msg/Imu',
  'sensor_msgs/msg/Image',
  'sensor_msgs/msg/CompressedImage',
  'sensor_msgs/msg/LaserScan',
  'sensor_msgs/msg/PointCloud2',
  'geometry_msgs/msg/Pose',
  'geometry_msgs/msg/PoseStamped',
  'geometry_msgs/msg/PoseArray',
  'geometry_msgs/msg/TransformStamped',
  'geometry_msgs/msg/Twist',
  'geometry_msgs/msg/TwistStamped',
  'geometry_msgs/msg/WrenchStamped',
  'std_msgs/msg/String',
  'std_msgs/msg/Float64MultiArray',
  'std_msgs/msg/Float32MultiArray',
  'std_msgs/msg/Bool',
  'std_msgs/msg/Int32',
  'std_msgs/msg/Float64',
  'tf2_msgs/msg/TFMessage',
  'nav_msgs/msg/Odometry',
  'trajectory_msgs/msg/JointTrajectory',
];


export function updateUploadPanel(page) {
  if (page === 'uploads' && typeof window !== 'undefined') {
    window.storageRefresh?.();
    window.platformRefreshRecords?.();
  }
}

export function setState(id, state) {
  const el = $(id);
  if(!el)return;
  el.textContent = state || '--';
  el.className = state === 'running' || state === '正常'
    ? 'running'
    : (state === 'error' || state === '无数据' ? 'error' : (state === '偏低' ? 'warning' : ''));
}

export function setText(id,value) {
  const el=$(id);
  if(el)el.textContent=value;
}

export function getPath(object,path) {
  return path.split('.').reduce((value,key)=>value?.[key],object);
}

export function setPath(object,path,value) {
  const keys=path.split('.');
  const last=keys.pop();
  const target=keys.reduce((acc,key)=>{
    if (!acc[key] || typeof acc[key] !== 'object') acc[key] = {};
    return acc[key];
  },object);
  target[last]=value;
}

export let simulationLastState = null;
export let datasetFormat = 'mcap';
export let controlMutationDepth = 0;
export let controlMutationPending = false;
export let configActionInFlight = false;
export let latestRecordingActive = false;
export let persistedConfig = null;
export let safetyGeneration = null;

export const controlMutationDepthSig = signal(0);
export const configActionInFlightSig = signal(false);
export const latestRecordingActiveSig = signal(false);
export const wsConnectedSig = signal(false);
export const safetyGenerationSig = signal(null);

export const pendingTopicRenames = new Map();
export function recordTopicRename(oldTopic, newTopic) {
  const from = String(oldTopic || '').trim();
  const to = String(newTopic || '').trim();
  if (!from || !to || from === to) return;
  let chainedOrigin = null;
  for (const [orig, cur] of pendingTopicRenames.entries()) {
    if (cur === from) {
      chainedOrigin = orig;
      break;
    }
  }
  if (chainedOrigin) {
    if (chainedOrigin === to) pendingTopicRenames.delete(chainedOrigin);
    else pendingTopicRenames.set(chainedOrigin, to);
  } else {
    pendingTopicRenames.set(from, to);
  }
}
export function clearPendingTopicRenames() {
  pendingTopicRenames.clear();
}
export function setConfigActionInFlight(value) {
  configActionInFlight = Boolean(value);
  configActionInFlightSig.value = configActionInFlight;
}
export function setLatestRecordingActive(value) {
  latestRecordingActive = Boolean(value);
  latestRecordingActiveSig.value = latestRecordingActive;
}
export function setSafetyGeneration(value) {
  const norm = typeof value === 'number' && Number.isInteger(value) && value >= 0 ? value : null;
  safetyGeneration = norm;
  safetyGenerationSig.value = norm;
}
export function cloneConfig(value) {
  if (!value || typeof value !== 'object') return value;
  return typeof structuredClone === 'function'
    ? structuredClone(value)
    : JSON.parse(JSON.stringify(value));
}
export function setConfig(value) { config = value; }
export function setPersistedConfig(value, { preserveTopicRenames = false } = {}) {
  persistedConfig = value && typeof value === 'object' ? cloneConfig(value) : null;
  if (!preserveTopicRenames) pendingTopicRenames.clear();
}

const _openSafeDialogs = new Set();
let _safeDialogZSeq = 9600;

function _syncSafeDialogBackdrop() {
  if (typeof document === 'undefined' || !document.body) return;
  for (const dlg of [..._openSafeDialogs]) {
    if (!dlg || (!dlg.open && !dlg.hasAttribute?.('open')) || dlg.isConnected === false) {
      _openSafeDialogs.delete(dlg);
      if (dlg?.style) dlg.style.zIndex = '';
    }
  }
  const hasOpen = _openSafeDialogs.size > 0;
  if (!hasOpen) _safeDialogZSeq = 9600;
  document.body.classList?.toggle?.('hc-dialog-open', hasOpen);
  let backdrop = document.getElementById?.('hcDialogBackdrop');
  if (hasOpen) {
    if (!backdrop && typeof document.createElement === 'function') {
      backdrop = document.createElement('div');
      backdrop.id = 'hcDialogBackdrop';
      backdrop.className = 'hc-dialog-backdrop';
      backdrop.setAttribute?.('aria-hidden', 'true');
      document.body.appendChild?.(backdrop);
    }
    if (backdrop) backdrop.hidden = false;
  } else if (backdrop) {
    backdrop.hidden = true;
  }
}

let _safeDialogEscBound = false;
function _ensureSafeDialogEsc() {
  if (_safeDialogEscBound || typeof document === 'undefined' || typeof document.addEventListener !== 'function') return;
  _safeDialogEscBound = true;
  document.addEventListener('keydown', event => {
    if (event.key !== 'Escape' || _openSafeDialogs.size === 0) return;
    const list = [..._openSafeDialogs];
    const top = list[list.length - 1];
    if (!top) return;
    let cancelled = false;
    try {
      if (typeof Event === 'function' && typeof top.dispatchEvent === 'function') {
        const ev = new Event('cancel', { cancelable: true });
        cancelled = !top.dispatchEvent(ev);
      }
    } catch (_) {}
    if (!cancelled) closeSafeDialog(top);
  });
}

export function openSafeDialog(dialog) {
  if (!dialog) return false;
  _ensureSafeDialogEsc();
  dialog.classList?.add?.('hc-modal-dialog');
  dialog.setAttribute?.('aria-modal', 'true');
  if (!dialog._hcSafeCloseBound && typeof dialog.addEventListener === 'function') {
    dialog._hcSafeCloseBound = true;
    dialog.addEventListener('close', () => {
      _openSafeDialogs.delete(dialog);
      dialog.classList?.remove?.('hc-modal-dialog');
      if (dialog.style) {
        dialog.style.zIndex = '';
      }
      _syncSafeDialogBackdrop();
    });
  }
  // Never call dialog.showModal(): native top-layer showModal() marks the entire
  // document outside <dialog> (including #stopButton) HTML5 inert and unclickable.
  if (typeof dialog.show === 'function') {
    try {
      if (!dialog.open) dialog.show();
    } catch (_) {}
  }
  if (!dialog.open) {
    dialog.setAttribute?.('open', '');
    try { dialog.open = true; } catch (_) {}
  }
  _openSafeDialogs.delete(dialog);
  _openSafeDialogs.add(dialog);
  _safeDialogZSeq = Math.min(9850, _safeDialogZSeq + 1);
  if (dialog.style) {
    dialog.style.zIndex = String(_safeDialogZSeq);
  }
  _syncSafeDialogBackdrop();
  return true;
}

export function closeSafeDialog(dialog) {
  if (!dialog) return;
  _openSafeDialogs.delete(dialog);
  dialog.classList?.remove?.('hc-modal-dialog');
  if (dialog.style) {
    dialog.style.zIndex = '';
  }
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
  _syncSafeDialogBackdrop();
}

export function openSafeConfirmDialog(message, options = {}) {
  const canRenderDialog = (
    typeof document !== 'undefined'
    && Boolean(document.body)
    && typeof document.body.appendChild === 'function'
    && typeof document.createElement === 'function'
  );
  if (!canRenderDialog) {
    const confirmFn = (typeof window !== 'undefined' && typeof window.confirm === 'function')
      ? window.confirm.bind(window)
      : (typeof confirm === 'function' ? confirm : null);
    if (confirmFn) {
      return Promise.resolve(Boolean(confirmFn(String(message || ''))));
    }
    return Promise.resolve(false);
  }
  const title = String(options.title || '请确认安全操作');
  const confirmLabel = String(options.confirmLabel || '确认执行');
  const cancelLabel = String(options.cancelLabel || '取消');
  return new Promise(resolve => {
    const existing = document.getElementById?.('hcSafeConfirmDialog');
    if (existing) {
      try { existing._hcSafeConfirmCancel?.(); } catch (_) {}
      try { closeSafeDialog(existing); } catch (_) {}
      try { existing.remove(); } catch (_) {}
    }
    const dialog = document.createElement('dialog');
    dialog.id = 'hcSafeConfirmDialog';
    dialog.setAttribute?.('aria-labelledby', 'hcSafeConfirmTitle');
    dialog.style.width = 'min(440px, calc(100vw - 32px))';
    dialog.style.maxWidth = '440px';

    const form = document.createElement('form');
    form.setAttribute?.('method', 'dialog');
    form.addEventListener?.('submit', event => {
      event.preventDefault?.();
    });

    const head = document.createElement('div');
    head.className = 'dialog-title';
    const heading = document.createElement('h2');
    heading.id = 'hcSafeConfirmTitle';
    heading.textContent = title;
    head.appendChild(heading);

    const body = document.createElement('p');
    body.className = 'form-help';
    body.style.margin = '14px 0 0';
    body.style.fontSize = '13px';
    body.style.lineHeight = '1.6';
    body.style.whiteSpace = 'pre-line';
    body.textContent = String(message || '');

    const actions = document.createElement('div');
    actions.className = 'dialog-actions';

    const cancelBtn = document.createElement('button');
    cancelBtn.type = 'button';
    cancelBtn.id = 'hcSafeConfirmCancel';
    cancelBtn.textContent = cancelLabel;

    const okBtn = document.createElement('button');
    okBtn.type = 'button';
    okBtn.id = 'hcSafeConfirmOk';
    okBtn.className = options.danger ? 'danger' : 'primary';
    okBtn.textContent = confirmLabel;

    actions.appendChild(cancelBtn);
    actions.appendChild(okBtn);
    form.appendChild(head);
    form.appendChild(body);
    form.appendChild(actions);
    dialog.appendChild(form);
    document.body.appendChild(dialog);

    let settled = false;
    const finish = result => {
      if (settled) return;
      settled = true;
      delete dialog._hcSafeConfirmCancel;
      try { closeSafeDialog(dialog); } catch (_) {}
      try { dialog.remove(); } catch (_) {}
      resolve(Boolean(result));
    };
    dialog._hcSafeConfirmCancel = () => finish(false);

    cancelBtn.addEventListener('click', () => finish(false));
    okBtn.addEventListener('click', () => finish(true));
    dialog.addEventListener('cancel', event => {
      event.preventDefault?.();
      finish(false);
    });
    dialog.addEventListener('close', () => finish(false));

    openSafeDialog(dialog);
    try { cancelBtn.focus?.(); } catch (_) {}
  });
}

if (typeof globalThis !== 'undefined') {
  globalThis.hcOpenDialog = openSafeDialog;
  globalThis.hcCloseDialog = closeSafeDialog;
  globalThis.hcConfirmDialog = openSafeConfirmDialog;
}
if (typeof window !== 'undefined') {
  window.hcOpenDialog = openSafeDialog;
  window.hcCloseDialog = closeSafeDialog;
  window.hcConfirmDialog = openSafeConfirmDialog;
}
export function syncControlSourceState(source, { forceInput = false } = {}) {
  const normalized = String(source || '').trim().toLowerCase();
  if (!['vr', 'motion', 'exoskeleton'].includes(normalized)) return;
  if (config && typeof config === 'object') {
    if (!config.ros || typeof config.ros !== 'object') config.ros = {};
    if (!config.ros.command_mux || typeof config.ros.command_mux !== 'object') config.ros.command_mux = {};
    config.ros.command_mux.source = normalized;
  }
  if (persistedConfig && typeof persistedConfig === 'object') {
    if (!persistedConfig.ros || typeof persistedConfig.ros !== 'object') persistedConfig.ros = {};
    if (!persistedConfig.ros.command_mux || typeof persistedConfig.ros.command_mux !== 'object') {
      persistedConfig.ros.command_mux = {};
    }
    persistedConfig.ros.command_mux.source = normalized;
  }
  const input = $('[data-path="ros.command_mux.source"]');
  if (input) {
    if (forceInput || input.dataset?.dirty !== '1') {
      input.value = normalized;
      if (forceInput && input.dataset) {
        delete input.dataset.dirty;
      }
    }
  }
}
export function setProfilesData(value) { profilesData = value; }
export function setWs(value) { ws = value; }
export function setWsConnected(value) {
  wsConnected = Boolean(value);
  wsConnectedSig.value = wsConnected;
}
export function setDiscoveredTopics(value) { discoveredTopics = value; }
export function setLatestTopicHealth(value) { latestTopicHealth = value; }
export function setSimulationLastState(value) { simulationLastState = value; }
export function setDatasetFormat(value) { datasetFormat = value; }
export function beginControlMutation() {
  controlMutationDepth += 1;
  controlMutationPending = true;
  controlMutationDepthSig.value = controlMutationDepth;
}
export function endControlMutation() {
  controlMutationDepth = Math.max(0, controlMutationDepth - 1);
  controlMutationPending = controlMutationDepth > 0;
  controlMutationDepthSig.value = controlMutationDepth;
}
export function setControlMutationPending(value) {
  controlMutationDepth = value ? Math.max(1, controlMutationDepth) : 0;
  controlMutationPending = controlMutationDepth > 0;
  controlMutationDepthSig.value = controlMutationDepth;
}
