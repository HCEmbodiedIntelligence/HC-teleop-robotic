// AUTO-GENERATED from middleware/core/static/modules/*.js via build_app_bundle.mjs.
// Edit modules/*.js instead of this file directly, then run build_app_bundle.mjs.
// --- modules/signals.js ---
// Lightweight zero-dependency reactive Signals primitive (Preact Signals semantics).
// Drives derived UI state (busy locks, E-Stop button, profile actions) from a single source of truth.
let activeObserver = null;
let batchDepth = 0;
const pendingEffects = new Set();

function flushPending() {
  if (batchDepth > 0) return;
  while (pendingEffects.size > 0) {
    const queue = [...pendingEffects];
    pendingEffects.clear();
    for (const fn of queue) fn();
  }
}

function batch(fn) {
  batchDepth += 1;
  try {
    return fn();
  } finally {
    batchDepth -= 1;
    flushPending();
  }
}

function signal(initialValue) {
  let current = initialValue;
  const subscribers = new Set();
  return {
    get value() {
      if (activeObserver) subscribers.add(activeObserver);
      return current;
    },
    set value(next) {
      if (Object.is(current, next)) return;
      current = next;
      for (const sub of [...subscribers]) {
        if (batchDepth > 0) pendingEffects.add(sub);
        else sub();
      }
    },
    peek() {
      return current;
    },
    subscribe(fn) {
      if (typeof fn !== 'function') return () => {};
      subscribers.add(fn);
      return () => subscribers.delete(fn);
    },
  };
}

function computed(derive) {
  let cached;
  let dirty = true;
  const subscribers = new Set();
  const markDirty = () => {
    if (dirty) return;
    dirty = true;
    for (const sub of [...subscribers]) {
      if (batchDepth > 0) pendingEffects.add(sub);
      else sub();
    }
  };
  return {
    get value() {
      if (activeObserver) subscribers.add(activeObserver);
      if (dirty) {
        const prev = activeObserver;
        activeObserver = markDirty;
        try {
          cached = derive();
          dirty = false;
        } finally {
          activeObserver = prev;
        }
      }
      return cached;
    },
    peek() {
      const prev = activeObserver;
      activeObserver = null;
      try {
        return this.value;
      } finally {
        activeObserver = prev;
      }
    },
  };
}

function effect(fn) {
  let disposed = false;
  let cleanup = null;
  const run = () => {
    if (disposed) return;
    if (typeof cleanup === 'function') {
      try { cleanup(); } catch (_) {}
      cleanup = null;
    }
    const prev = activeObserver;
    activeObserver = run;
    try {
      cleanup = fn() || null;
    } finally {
      activeObserver = prev;
    }
  };
  run();
  return () => {
    disposed = true;
    pendingEffects.delete(run);
    if (typeof cleanup === 'function') {
      try { cleanup(); } catch (_) {}
      cleanup = null;
    }
  };
}

// --- modules/state.js ---
// Shared application state, constants, reactive signals, and lightweight DOM helpers.

const DEFAULT_TOPIC_DESCRIPTIONS={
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
const $ = (selector, root=document) => typeof root?.querySelector === 'function' ? root.querySelector(selector) : null;
const $$ = (selector, root=document) => typeof root?.querySelectorAll === 'function' ? [...root.querySelectorAll(selector)] : [];
let config = null;
let profilesData = {active:'', profiles:[], standard_topics:{}};
let ws = null;
let wsConnected = false;
const titles = {overview:'状态监控', topics:'话题录制', datasets:'数据集管理', uploads:'上传管理', logs:'运行日志', config:'系统配置'};
let discoveredTopics = [];
let latestTopicHealth = {};
const standardTopicStandards = {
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
const standardTopicTypes = {
  vr_frame: 'std_msgs/msg/String',
  joint_state:'sensor_msgs/msg/JointState', joint_target:'sensor_msgs/msg/JointState',
  joint_command:'sensor_msgs/msg/JointState', ee_target:'geometry_msgs/msg/PoseArray',
  ee_visual_target:'geometry_msgs/msg/PoseArray', ee_actual:'geometry_msgs/msg/PoseArray',
  solver_state:'sensor_msgs/msg/JointState', base_move:'std_msgs/msg/Float64MultiArray',
};

const STANDARD_ROS_TYPES = [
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


function updateUploadPanel(page) {
  if (page === 'uploads' && typeof window !== 'undefined') {
    window.storageRefresh?.();
    window.platformRefreshRecords?.();
  }
}

function setState(id, state) {
  const el = $(id);
  if(!el)return;
  el.textContent = state || '--';
  el.className = state === 'running' || state === '正常'
    ? 'running'
    : (state === 'error' || state === '无数据' ? 'error' : (state === '偏低' ? 'warning' : ''));
}

function setText(id,value) {
  const el=$(id);
  if(el)el.textContent=value;
}

function getPath(object,path) {
  return path.split('.').reduce((value,key)=>value?.[key],object);
}

function setPath(object,path,value) {
  const keys=path.split('.');
  const last=keys.pop();
  const target=keys.reduce((acc,key)=>{
    if (!acc[key] || typeof acc[key] !== 'object') acc[key] = {};
    return acc[key];
  },object);
  target[last]=value;
}

let simulationLastState = null;
let datasetFormat = 'mcap';
let controlMutationDepth = 0;
let controlMutationPending = false;
let configActionInFlight = false;
let latestRecordingActive = false;
let persistedConfig = null;
let safetyGeneration = null;

const controlMutationDepthSig = signal(0);
const configActionInFlightSig = signal(false);
const latestRecordingActiveSig = signal(false);
const wsConnectedSig = signal(false);
const safetyGenerationSig = signal(null);

const pendingTopicRenames = new Map();
function recordTopicRename(oldTopic, newTopic) {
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
function clearPendingTopicRenames() {
  pendingTopicRenames.clear();
}
function setConfigActionInFlight(value) {
  configActionInFlight = Boolean(value);
  configActionInFlightSig.value = configActionInFlight;
}
function setLatestRecordingActive(value) {
  latestRecordingActive = Boolean(value);
  latestRecordingActiveSig.value = latestRecordingActive;
}
function setSafetyGeneration(value) {
  const norm = typeof value === 'number' && Number.isInteger(value) && value >= 0 ? value : null;
  safetyGeneration = norm;
  safetyGenerationSig.value = norm;
}
function cloneConfig(value) {
  if (!value || typeof value !== 'object') return value;
  return typeof structuredClone === 'function'
    ? structuredClone(value)
    : JSON.parse(JSON.stringify(value));
}
function setConfig(value) { config = value; }
function setPersistedConfig(value, { preserveTopicRenames = false } = {}) {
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

function openSafeDialog(dialog) {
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

function closeSafeDialog(dialog) {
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

function openSafeConfirmDialog(message, options = {}) {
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
function syncControlSourceState(source, { forceInput = false } = {}) {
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
function setProfilesData(value) { profilesData = value; }
function setWs(value) { ws = value; }
function setWsConnected(value) {
  wsConnected = Boolean(value);
  wsConnectedSig.value = wsConnected;
}
function setDiscoveredTopics(value) { discoveredTopics = value; }
function setLatestTopicHealth(value) { latestTopicHealth = value; }
function setSimulationLastState(value) { simulationLastState = value; }
function setDatasetFormat(value) { datasetFormat = value; }
function beginControlMutation() {
  controlMutationDepth += 1;
  controlMutationPending = true;
  controlMutationDepthSig.value = controlMutationDepth;
}
function endControlMutation() {
  controlMutationDepth = Math.max(0, controlMutationDepth - 1);
  controlMutationPending = controlMutationDepth > 0;
  controlMutationDepthSig.value = controlMutationDepth;
}
function setControlMutationPending(value) {
  controlMutationDepth = value ? Math.max(1, controlMutationDepth) : 0;
  controlMutationPending = controlMutationDepth > 0;
  controlMutationDepthSig.value = controlMutationDepth;
}

// --- modules/api.js ---
let authPromptPromise = null;

function toast(message, error=false) {
  const el = $('#toast');
  el.textContent = message;
  el.className = error ? 'show error' : 'show';
  clearTimeout(toast.timer);
  toast.timer = setTimeout(() => el.className='', 3200);
}
if (typeof window !== 'undefined') {
  window.toast = toast;
}

async function submitAuthToken(token) {
  const loginResp = await fetch('/api/auth/login', {
    method: 'POST',
    credentials: 'same-origin',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ token: String(token).trim() }),
  });
  if (!loginResp.ok) return false;
  if (!wsConnected && typeof connectWebSocket === 'function' && typeof WebSocket === 'function') {
    try {
      connectWebSocket();
    } catch (_) {}
  }
  return true;
}

function authenticateWithDialog() {
  if (typeof document === 'undefined' || typeof document.createElement !== 'function' || !document.body) {
    return null;
  }
  const existing = document.getElementById?.('hcAuthDialog');
  if (existing) existing.remove?.();
  const dialog = document.createElement('dialog');
  if (typeof dialog.show !== 'function' && typeof dialog.showModal !== 'function') return null;
  dialog.id = 'hcAuthDialog';
  dialog.setAttribute('aria-labelledby', 'hcAuthTitle');
  dialog.style.width = 'min(440px, calc(100vw - 32px))';
  dialog.style.overscrollBehavior = 'contain';
  dialog.innerHTML = `
    <form novalidate>
      <div class="dialog-title">
        <div>
          <h1 id="hcAuthTitle" style="margin:0;font-size:16px;">连接认证</h1>
          <p class="form-help">当前连接需要认证令牌，请输入服务启动日志中的 LAN session token。</p>
        </div>
        <button type="button" id="hcAuthClose" class="dialog-close" aria-label="关闭">&times;</button>
      </div>
      <label for="hcAuthTokenInput" style="display:block;margin-top:12px;">认证令牌 (Token)</label>
      <input id="hcAuthTokenInput" name="token" type="password" autocomplete="current-password"
             autocorrect="off" autocapitalize="none" spellcheck="false" enterkeyhint="done"
             required autofocus style="width:100%;min-height:44px;box-sizing:border-box;margin-top:6px;">
      <p id="hcAuthError" role="status" aria-live="polite" style="color:var(--red,#cf1322);font-size:12px;min-height:1.2em;margin:6px 0 0;"></p>
      <div class="dialog-actions">
        <button type="button" id="hcAuthCancel">取消</button>
        <button type="submit" id="hcAuthSubmit" class="primary">登录</button>
      </div>
    </form>`;
  document.body.appendChild(dialog);
  const form = dialog.querySelector('form');
  const input = dialog.querySelector('#hcAuthTokenInput');
  const errEl = dialog.querySelector('#hcAuthError');
  const submitBtn = dialog.querySelector('#hcAuthSubmit');
  const closeBtn = dialog.querySelector('#hcAuthClose');
  const cancelBtn = dialog.querySelector('#hcAuthCancel');
  return new Promise(resolve => {
    let settled = false;
    const finish = ok => {
      if (settled) return;
      settled = true;
      closeSafeDialog(dialog);
      dialog.remove?.();
      resolve(ok);
    };
    input?.addEventListener?.('input', () => {
      if (errEl) errEl.textContent = '';
    });
    closeBtn?.addEventListener?.('click', () => finish(false));
    cancelBtn?.addEventListener?.('click', () => finish(false));
    dialog.addEventListener?.('cancel', () => finish(false));
    form?.addEventListener?.('submit', async e => {
      e.preventDefault();
      const val = String(input?.value || '').trim();
      if (!val) {
        if (errEl) errEl.textContent = '请输入认证令牌。';
        input?.focus?.();
        return;
      }
      if (submitBtn) submitBtn.disabled = true;
      try {
        const ok = await submitAuthToken(val);
        if (ok) {
          finish(true);
        } else {
          if (errEl) errEl.textContent = '令牌无效，请核对启动日志后重试。';
          input?.focus?.();
        }
      } catch (_) {
        if (errEl) errEl.textContent = '认证请求失败，请检查网络连接。';
      } finally {
        if (submitBtn) submitBtn.disabled = false;
      }
    });
    openSafeDialog(dialog);
  });
}

async function ensureAuthenticated() {
  if (authPromptPromise) return authPromptPromise;
  authPromptPromise = (async () => {
    if (typeof fetch !== 'function') return false;
    try {
      const statusResp = await fetch('/api/auth/status', { credentials: 'same-origin' });
      if (statusResp?.ok) {
        const st = await statusResp.json();
        if (st?.authenticated) return true;
      }
    } catch (_) {}
    const dialogPromise = authenticateWithDialog();
    if (dialogPromise !== null) return dialogPromise;
    const promptFn = (typeof window !== 'undefined' && typeof window.prompt === 'function')
      ? window.prompt.bind(window)
      : (typeof prompt === 'function' ? prompt : null);
    if (!promptFn) return false;
    const token = promptFn('当前连接需要认证令牌，请输入服务启动日志中的 LAN session token：');
    if (!token || !String(token).trim()) return false;
    const ok = await submitAuthToken(token);
    if (!ok && typeof toast === 'function') toast('令牌无效，认证失败', true);
    return ok;
  })().finally(() => {
    authPromptPromise = null;
  });
  return authPromptPromise;
}

async function api(url, options={}) {
  const retried = Boolean(options._authRetried);
  const background = Boolean(options._background);
  const timeoutMs = Number(options._timeoutMs) > 0 ? Number(options._timeoutMs) : 0;
  const request = {credentials: 'same-origin', ...options};
  delete request._authRetried;
  delete request._background;
  delete request._timeoutMs;
  const isFormData = typeof FormData !== 'undefined' && request.body instanceof FormData;
  if (request.body && !isFormData) {
    request.headers = {'Content-Type':'application/json', ...(request.headers||{})};
  }
  let timeoutTimer = null;
  let timedOut = false;
  let onParentAbort = null;
  const parentSignal = request.signal;
  if (timeoutMs > 0 && typeof AbortController === 'function') {
    const timedController = new AbortController();
    if (parentSignal) {
      if (parentSignal.aborted) {
        timedController.abort();
      } else if (typeof parentSignal.addEventListener === 'function') {
        onParentAbort = () => {
          try { timedController.abort(); } catch (_) {}
        };
        parentSignal.addEventListener('abort', onParentAbort, { once: true });
      }
    }
    timeoutTimer = setTimeout(() => {
      timedOut = true;
      try { timedController.abort(); } catch (_) {}
    }, timeoutMs);
    request.signal = timedController.signal;
  }
  let response;
  try {
    response = await fetch(url, request);
  } catch (err) {
    if (timedOut && !parentSignal?.aborted) {
      const timeoutErr = new Error(`请求超时（${Math.max(1, Math.round(timeoutMs / 1000))}s），请检查连接或稍后重试`);
      timeoutErr.name = 'TimeoutError';
      timeoutErr.isTimeout = true;
      throw timeoutErr;
    }
    throw err;
  } finally {
    if (timeoutTimer !== null) clearTimeout(timeoutTimer);
    if (onParentAbort && parentSignal && typeof parentSignal.removeEventListener === 'function') {
      parentSignal.removeEventListener('abort', onParentAbort);
    }
  }
  if (!response.ok) {
    const body=await response.text();
    let payload;
    try {payload=JSON.parse(body);} catch(_) {}
    if (
      response.status === 401
      && !background
      && url !== '/api/auth/login'
      && !retried
      && typeof ensureAuthenticated === 'function'
    ) {
      if (await ensureAuthenticated()) {
        return api(url, { ...options, _authRetried: true });
      }
    }
    if(payload?.control_runtime)renderControlRuntime(payload.control_runtime);
    const topError = payload?.error || payload?.reason || payload?.detail || payload?.message;
    const runtimeError = payload?.control_runtime?.error;
    const errText = (topError && runtimeError && !String(topError).includes(String(runtimeError)))
      ? `${topError}（${runtimeError}）`
      : (topError || runtimeError || body || `${response.status}`);
    const error = new Error(errText);
    error.status = response.status;
    if (payload && typeof payload === 'object') error.payload = payload;
    throw error;
  }
  if (typeof response.json === 'function') {
    return response.json();
  }
  const rawText = typeof response.text === 'function' ? await response.text() : '';
  return rawText ? JSON.parse(rawText) : {};
}

function notifyConfigApplied(result,message) {
  renderControlRuntime(result.control_runtime);
  const runtime=result.control_runtime;
  if(runtime?.state==='running') {
    toast(`${message}；控制进程已同步重启。请重新使能，并松开再按 Grip 接管。${result.server_restart_required?'服务地址或配置目录变更仍需重启入口。':''}`);
  } else {
    toast(`${message}；${runtime?.state==='unmanaged'?'控制进程未托管，需手动重启遥操入口':runtime?.state==='stopped'?'控制进程未运行':'尚未确认控制进程生效'}`,true);
  }
}

async function configAction(action) {
  if (isControlBusy()) return;
  setConfigActionInFlight(true);
  beginControlMutation();
  syncControlBusyUi();
  setText('#controlRuntimeStatus','正在应用配置并等待控制进程重启…');
  try {await action();}
  catch(error){toast(`配置应用未完成：${error.message}`,true);}
  finally {
    setConfigActionInFlight(false);
    endControlMutation();
    syncControlBusyUi();
  }
}

// --- modules/telemetry.js ---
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

function createSimulationWsBridge() {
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

function renderControlRuntime(runtime) {
  const el=$('#controlRuntimeStatus');
  if(!el)return;
  const labels={running:'运行中',failed:'启动失败',stopped:'已停止',unmanaged:'未托管，需手动重启遥操入口'};
  el.textContent=runtime
    ?`控制进程：${labels[runtime.state]||runtime.state}；模型：${runtime.profile_id||'未选择'}${runtime.error?`；${runtime.error}`:''}`
    :'控制进程状态未知，尚未确认配置生效';
}


function messageState(info) {
  if(!info?.has_data)return ['无数据','0.0 Hz','error'];
  if(info.state==='low_rate')return ['偏低',`${Number(info.hz||0).toFixed(1)} Hz`,'warning'];
  return ['正常',`${Number(info.hz||0).toFixed(1)} Hz`,'running'];
}

const NON_MUTATING_ACTION_IDS = new Set(['open_logs', 'open_config', 'open_topics', 'reclaim_storage']);

const isControlBusySig = computed(() => (
  controlMutationDepthSig.value > 0
  || interventionPendingSig.value
  || blockerActionPendingSig.value
  || safetyStopInFlightSig.value
  || safetyResumeInFlightSig.value
));

const isEmergencyStopModeSig = computed(() => (
  safetyOutputEnabledSig.value !== false
  || safetyResumeInFlightSig.value
  || blockerResumeInFlightSig.value
));

function isControlBusy() {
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

function getSafetyGuardSnapshot() {
  return {
    stopSeq: clientSafetyStopSeq,
    safetyGen: latestSafetyGeneration,
    sessionId: latestSafetySessionId,
  };
}

function hasSafetyGuardChanged(snapshot) {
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

function syncSafetyFreshness() {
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

function syncConfigActionButtons() {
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

function syncControlBusyUi() {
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

function renderIntervention(status,capture) {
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

function humanizeInterventionError(message) {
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
async function executeBlockerAction(actionId) {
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

function bindInterventionControls() {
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

function renderInterventionCaptureHint() {
  if(interventionStatus?.recording_enabled===false) {
    setText('#interventionCaptureHint','自动录制已关闭：接管与交还不会自动创建录制；手柄左 X 开始录制，左 Y 停止录制，与普通遥操作相同。');
    return;
  }
  const full=$('#interventionCaptureMode')?.value==='full_session';
  setText('#interventionCaptureHint',full?
    '从启用 DAgger 到退出 DAgger 连续录制，包括模型动作执行、人工接管和暂停，并保留接管标记；使用“话题录制”中勾选的数据项。':
    '自动录制开启时，每次人工接管（含接管回零）单独保存；使用“话题录制”中勾选的数据项。');
}

function renderCommandMux(ros) {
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

function renderJointMonitor() {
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

function scheduleJointMonitorRender() {
  if(jointMonitorRenderTimer!==null)return;
  jointMonitorRenderTimer=setTimeout(()=>{
    jointMonitorRenderTimer=null;
    if(!$('#overview')?.classList.contains('hidden'))renderJointMonitor();
  },100);
}

function updateJointMonitor(event,kind) {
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

function renderControlPipeline(ros) {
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

let safetyOutputEnabled=null;
let safetyRequestPending=false;
let safetyStatusReceivedAt=0;

function renderSafetyButton(ros, replayWaiting = false, readiness = null) {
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

async function toggleSafety() {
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

function renderGlobalBlockers(blockers) {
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

function renderPerformanceMonitor(perf) {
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

function renderStatus(data, { authoritativeSession = false } = {}) {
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

function protocolLabel(version) {
  return version===1 ? '协议 v1 · 不含手柄输入' : `协议 v${version||'--'}`;
}

function renderController(side,input) {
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

function renderVrPose(pose) {
  const tracking=pose.tracking||{};
  for(const name of ['Head','Left','Right']) {
    const indicator=$('#track'+name);
    if(indicator)indicator.className=tracking[name.toLowerCase()]?'online':'offline';
  }
}

function queueVrPose(pose) {
  pendingVrPose=pose;
  if(vrPoseFramePending)return;
  vrPoseFramePending=true;
  requestAnimationFrame(()=>{
    vrPoseFramePending=false;
    if(pendingVrPose)renderVrPose(pendingVrPose);
    pendingVrPose=null;
  });
}

function renderTeleopStatus(event) {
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

function isPageVisible() {
  if (typeof document === 'undefined') return true;
  if (document.hidden === true) return false;
  if (typeof document.visibilityState === 'string' && document.visibilityState !== 'visible') return false;
  return true;
}

async function refreshStatus({ background = false } = {}) {
  try {
    const status = await fetchStatusSnapshot({ background, timeoutMs: 4000 });
    if (status) renderStatus(status);
    return status;
  } catch (_) {
    renderSafetyButton({});
  }
}

function updateStatusPolling({ immediate = false } = {}) {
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

function connectWebSocket() {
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

// --- modules/camera.js ---
const headsetCameraSlots = [
  ['head', '头部相机'], ['overhead', '俯视相机'],
  ['d405_left', '左腕相机'], ['d405_right', '右腕相机'],
];
function cameraStreams(sourceConfig = config) {
  const camera=sourceConfig?.camera||{};
  const existing=camera.streams||[];
  if(existing.length>=4)return existing;
  const defaults=headsetCameraSlots.map(([id,name],index)=>({
    id,name,enabled:index===0&&Boolean(camera.enabled),
    topic:index===0?(camera.custom_topic||camera.topic||'/observation/cameras/head/color/compressed'):`/observation/cameras/${id}/color/compressed`,
    width:camera.width||640,height:camera.height||400,fps:camera.fps||30,codec:camera.codec||'H264',
  }));
  return [...existing,...defaults.filter(item=>!existing.some(stream=>stream.id===item.id))].slice(0,4);
}
function projectionTopicChoices() {
  return customRecordingRules().filter(item=>
    ['sensor_msgs/msg/Image','sensor_msgs/msg/CompressedImage'].includes(item.type));
}
function renderCameraTopicOptions() {
  // Refresh choices after the custom-topic list changes, keeping pending picks.
  const pending=new Map($$('[data-camera-select]').map(select=>[select.dataset.cameraSelect,select.value]));
  const codecs=new Map($$('[data-camera-codec]').map(select=>[select.dataset.cameraCodec,select.value]));
  renderCameraStreams(pending,codecs);
}
function renderCameraStreams(pending=new Map(),codecs=new Map()) {
  const container=$('#cameraStreamCards');if(!container)return;
  container.textContent='';
  const choices=projectionTopicChoices();
  for(const [index,stream] of cameraStreams().entries()) {
    const row=document.createElement('tr');
    const number=document.createElement('td');number.textContent=`${index+1}号相机`;
    const topicCell=document.createElement('td');
    const select=document.createElement('select');select.dataset.cameraSelect=stream.id;
    select.setAttribute('aria-label',`${index+1}号相机图像话题`);
    const none=document.createElement('option');none.value='';none.textContent='不投射';select.append(none);
    for(const item of choices){
      const option=document.createElement('option');option.value=item.topic;option.textContent=item.topic;select.append(option);
    }
    const selected=pending.has(stream.id)?pending.get(stream.id):(stream.enabled!==false?stream.topic:'');
    select.value=choices.some(item=>item.topic===selected)?selected:'';
    topicCell.append(select);
    const codecSelect=document.createElement('select');codecSelect.dataset.cameraCodec=stream.id;
    codecSelect.setAttribute('aria-label',`${index+1}号相机视频编码`);
    for(const [value,label] of [['H264','H.264（支持硬编）'],['VP8','VP8（支持 FEC，软件编码）']]){
      const option=document.createElement('option');option.value=value;option.textContent=label;codecSelect.append(option);
    }
    codecSelect.value=codecs.get(stream.id)||stream.codec||config.camera.codec||'H264';
    topicCell.append(codecSelect);
    const status=document.createElement('td');status.className='camera-status';status.dataset.cameraStatus=stream.id;
    status.textContent='正在读取状态…';
    row.append(number,topicCell,status);container.append(row);
  }
}
function collectCameraStreams(targetConfig = config) {
  const selects=$$('[data-camera-select]');if(!selects.length)return;
  if(!targetConfig.camera || typeof targetConfig.camera !== 'object') targetConfig.camera = {};
  const previous=cameraStreams(targetConfig);
  const choices=projectionTopicChoices();
  targetConfig.camera.streams=selects.map(select=>{
    const stream={...previous.find(item=>item.id===select.dataset.cameraSelect)};
    const topic=select.value;
    const codecSelect=$$('[data-camera-codec]').find(input=>input.dataset.cameraCodec===stream.id);
    if(codecSelect)stream.codec=codecSelect.value;
    if(!topic)return {...stream,enabled:false};
    const item=choices.find(item=>item.topic===topic);
    if(!item)throw new Error('请先在下方自定义话题列表配置图像话题');
    return {...stream,topic,type:item.type,custom_topic:'',enabled:true};
  });
  targetConfig.camera.source='ros';
}
// Prefer the pipeline's common window. Legacy servers still use topic health.
function cameraActualFps(stream,health) {
  const commonWindow=Number(stream?.fps_window_seconds)>0;
  if(!commonWindow && health && !health.has_data)return 0;
  const fps=Number(commonWindow ? stream.capture_fps : health ? health.hz : stream?.capture_fps);
  return Number.isFinite(fps)&&fps>0?fps:0;
}
function cameraMetric(value,digits=1,suffix='') {
  return value!=null && Number.isFinite(Number(value)) && Number(value)>=0
    ? `${Number(value).toFixed(digits)}${suffix}` : '--';
}
function cameraMonitorShortSummary(stream,health) {
  if(!stream)return '未启用 / 尚未应用';
  if(stream.error)return `异常：${stream.error}`;
  const inputFps=cameraActualFps(stream,health);
  const parts=[inputFps>0?'接收中':'等待图像',`输入 ${inputFps.toFixed(1)} FPS`];
  if(stream.webrtc_output_fps!=null)parts.push(`输出 ${cameraMetric(stream.webrtc_output_fps)} FPS`);
  if(stream.webrtc_feedback_received)parts.push(`丢包 ${cameraMetric(stream.webrtc_fraction_lost_pct,2,'%')}`);
  if(stream.webrtc_rtt_ms!=null)parts.push(`RTT ${cameraMetric(stream.webrtc_rtt_ms)} ms`);
  if(stream.webrtc_bitrate_mbps!=null)parts.push(`${cameraMetric(stream.webrtc_bitrate_mbps,2)} Mbps`);
  return parts.join(' · ');
}
function cameraMonitorSummary(stream,health) {
  if(!stream)return '未启用 / 尚未应用';
  if(stream.error)return `异常：${stream.error}`;
  const inputFps=cameraActualFps(stream,health);
  const submitFps=stream.webrtc_submit_fps ?? stream.webrtc_send_fps;
  const codec=stream.webrtc_codec||stream.codec||'未知';
  const window=Number(stream.fps_window_seconds)>0
    ? `同窗 ${cameraMetric(stream.fps_window_seconds)} s` : '独立统计窗口';
  const receiver=stream.receiver_reported && !stream.receiver_stale
    ? `头显解码 ${cameraMetric(stream.receiver_decoded_fps)} FPS · 渲染回调 ${cameraMetric(stream.receiver_render_fps)} FPS · 冻结 ${cameraMetric(stream.receiver_freeze_duration_ms)} ms`
    : '头显显示帧率 未上报';
  const backend=stream.encoder_backend_actual || '--';
  const qos=stream.media_qos?.state || 'disabled';
  const fec=stream.webrtc_fec;
  const fecText=fec ? `${fec.state}${fec.reason ? '（'+fec.reason+'）' : ''} · 校验包 ${cameraMetric(fec.fec_packets,0)} · 冗余 ${cameraMetric(fec.overhead_pct,1,'%')} · 接收FEC ${cameraMetric(stream.receiver_fec_packets_received,0)}` : '未启用';
  const loss=stream.webrtc_feedback_received
    ? cameraMetric(stream.webrtc_fraction_lost_pct,2,'%') : '未收到反馈';
  return `${inputFps>0?'正在接收':'等待图像'} · ${window} · ROS输入 ${inputFps.toFixed(1)} FPS · 图像解码 ${cameraMetric(stream.decoded_fps)} FPS/${cameraMetric(stream.jpeg_decode_ms)} ms · 编码输入 ${cameraMetric(submitFps)} FPS · RTP输出 ${cameraMetric(stream.webrtc_output_fps)} FPS · ${codec}编码器内 ${cameraMetric(stream.webrtc_encode_ms)} ms · 发送处理 ${cameraMetric(stream.webrtc_submit_to_transport_ms)} ms · 其中传输调用 ${cameraMetric(stream.webrtc_transport_ms)} ms · 本地覆盖 ${cameraMetric(stream.decode_frames_overwritten,0)} 帧/跳帧 ${cameraMetric(stream.webrtc_frames_skipped,0)} 帧 · 网络丢包 ${loss} · ${receiver} · 编码后端 ${backend}${stream.encoder_fallback_reason ? `（回退：${stream.encoder_fallback_reason}）` : ''} · 发送P95/P99 ${cameraMetric(stream.webrtc_submit_to_transport_p95_ms)}/${cameraMetric(stream.webrtc_submit_to_transport_p99_ms)} ms · DSCP ${qos} · FEC ${fecText} · 已配置码率 ${cameraMetric(stream.encoder_configured_bitrate == null ? null : stream.encoder_configured_bitrate/1000000,2)} Mbps/重配 ${cameraMetric(stream.encoder_reconfigurations,0)} 次 · 码率 ${cameraMetric(stream.webrtc_bitrate_mbps,2)}/${cameraMetric(stream.webrtc_target_bitrate_mbps,2)} Mbps · RTT ${cameraMetric(stream.webrtc_rtt_ms)} ms · 头显连接 ${stream.peers||0}`;
}
function cameraMonitorHelp(stream) {
  const timing=Number(stream?.fps_window_seconds)>0
    ? `各阶段 FPS 使用同一个最近 ${stream.fps_window_seconds} 秒窗口；跨窗口完成的帧可能造成短时帧数差异。`
    : '当前服务尚未提供统一统计窗口。';
  return timing+' 编码器内耗时只覆盖编解码调用。发送处理从提交新帧到最后一个 RTP 包交给本机传输层，包含编码排队、线程唤醒、编码、封包、加密和 UDP 提交；其中传输调用为加密和 UDP 提交部分，不能重复相加。RTP 输出不代表头显接收或显示。覆盖为解码前压缩帧被替换，跳帧为解码后未送入编码器的中间帧，计数按本次连接累计；网络丢包来自头显 RTCP 反馈，与本地跳帧分别统计。接入 receiver.html 或遥测SDK后可回传接收、解码与渲染回调指标；渲染回调不等于物理屏幕显示，未同步时钟不推算端到端延迟。';
}
function cameraBackendSummary(camera) {
  const streams=(camera?.streams||[]).filter(stream=>!['disabled','stopped'].includes(stream.state));
  if(!streams.length)return '暂无运行中的视频流';
  const labels={jetson:'Jetson GStreamer 硬编',nvenc:'NVENC 硬编',x264:'x264 软件编码','software-vp8':'VP8 软件编码'};
  return streams.map(stream=>{
    const backend=labels[stream.encoder_backend_actual]||'实际编码后端尚未上报';
    const fallback=stream.encoder_fallback_reason?'（已回退，详情见实时监控）':'';
    return `${stream.name||stream.id}：${backend}${fallback} · ${stream.webrtc_codec||stream.codec||'--'}`;
  }).join('；');
}
function cameraFecHint(camera) {
  if(!camera?.fec?.enabled)return '';
  const streams=(camera.streams?.length?camera.streams:[camera]).filter(stream=>stream.enabled!==false);
  const codecs=streams.map(stream=>String(stream.codec||camera.codec||'H264').toUpperCase());
  if(!codecs.length)return '请先启用需要投射的相机。';
  if(codecs.every(codec=>codec==='VP8'))return 'FEC 将用于 VP8 流；是否生效以保存后的协商状态为准。';
  if(codecs.includes('VP8'))return 'FEC 仅用于 VP8 流；H.264 流继续使用普通视频与 RTX。';
  return '当前相机均为 H.264：本版 FEC 不生效，硬编仍可正常使用。需要 FEC 时请为相机选择 VP8。';
}
function renderCameraCompatibilityHint() {
  const target=$('#cameraFecCompatibility');if(!target)return;
  const camera={...(config?.camera||{})};
  const toggle=$('[data-path="camera.fec.enabled"]');
  camera.fec={...(camera.fec||{}),enabled:toggle?toggle.checked:Boolean(camera.fec?.enabled)};
  camera.streams=(camera.streams||[]).map(stream=>{
    const codec=$$('[data-camera-codec]').find(input=>input.dataset.cameraCodec===stream.id);
    const topic=$$('[data-camera-select]').find(input=>input.dataset.cameraSelect===stream.id);
    return {...stream,codec:codec?codec.value:stream.codec,enabled:topic?Boolean(topic.value):stream.enabled};
  });
  const text=cameraFecHint(camera);target.textContent=text;target.hidden=!text;
}
function renderCameraStatus(camera,health={}) {
  const backendStatus=$('#cameraBackendStatus');
  if(backendStatus)backendStatus.textContent=cameraBackendSummary(camera);
  renderCameraCompatibilityHint();
  for(const element of $$('[data-camera-status]')){
    const stream=(camera.streams||[]).find(item=>item.id===element.dataset.cameraStatus);
    element.textContent=cameraMonitorSummary(stream,health[stream?.custom_topic||stream?.topic]);
    element.title=cameraMonitorHelp(stream);
    const topic=document.createElement('div');topic.className='camera-active-topic';
    topic.textContent=stream?`当前生效话题：${stream.custom_topic||stream.topic}`:'保存并应用配置后开始监控';
    element.append(topic);
  }
}

// --- modules/recording.js ---
function updateRecordingFormatFields() {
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

function exportProgressText(progress={}) {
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

function datasetUnavailable(file) {
  return Boolean(file.is_current) || ((isLeRobotDataset(file) || file.format === 'CAPTURE_BUNDLE') && ['pending','queued','running','exporting','paused','draining','error','failed'].includes(file.export_state));
}

function renderDatasetExportProgress(cell, file) {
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

function recordingExportSummary(status={}) {
  const state=status.export_progress?.state || status.export_state;
  const error=status.export_progress?.state ? status.export_progress.error : status.export_error;
  const prefix = status.format === 'mcap_mp4' ? '视频打包' : 'LeRobot';
  if(error) return `${prefix} 导出失败：${error}`;
  if(!state || state==='idle' || state==='disabled') return '';
  const labels={pending:'等待生成',queued:'等待生成',running:'正在生成',exporting:'正在生成',paused:'已暂停（录制优先）',completed:'已生成',complete:'已生成',done:'已生成',failed:'导出失败',error:'导出失败'};
  const progress = status.export_progress ? ` · ${exportProgressText(status.export_progress)}` : '';
  return `${prefix} ${labels[state] || state}${progress}${status.lerobot_path ? ` · ${status.lerobot_path}` : ''}`;
}

function renderRecordingExport(status) {
  const element=$('#recordingExportStatus');
  if(!element) return;
  const text=recordingExportSummary(status);
  element.textContent=text;
  element.hidden=!text;
  const state=status.export_progress?.state || status.export_state;
  const error=status.export_progress?.state ? status.export_progress.error : status.export_error;
  element.className=error || ['failed','error'].includes(state) ? 'dialog-error' : 'muted';
}

function standardTopicSet() {
  return new Set(Object.values(profilesData.standard_topics||{}));
}

function customRecordingRules() {
  const standard = standardTopicSet();
  return (config?.ros?.subscriptions||[]).filter(item=>(item.outputs||[]).includes('record') && !standard.has(item.topic));
}

function setTopicRecording(topic,type,enabled,maxHz=0,description=undefined) {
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

function renderTopicHealthBadge(topic, defaultMinHz = 10, defaultTargetHz = 50) {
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

function updateReadinessBanner(data = {}) {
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

let editingRecordingItem=null;

function openRecordingEditor(item=null) {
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

function saveRecordingEditor(event) {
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

function renderRecordingRules() {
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


function renderRecordTypeOptions(selectedType=undefined) {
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

async function loadTopics() {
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

// --- modules/config.js ---
function renderConfig() {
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

function collectConfig(scope = 'all') {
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

function renderStandardTopics() {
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

function renderConfigInterface() {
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

function renderProfileDetail() {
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

function renderProfiles(preselect='') {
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

async function loadProfiles(preselect='') {
  try {
    setProfilesData(await api('/api/robot-profiles'));
    profilesData.standard_topics={vr_frame:config?.vr?.data_topic||'/vrdata',...profilesData.standard_topics};
    renderProfiles(preselect);
  } catch(error) {
    toast(`机器人配置加载失败：${error.message}`,true);
  }
}


function configureProfileDialog() {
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


function renderRuntimeDomain(value) {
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

// --- modules/dataset_downloads.js ---
// Job metadata stays small; archives are streamed by the browser, never held in JS memory.
const datasetDownloadJobs = new Map();
const datasetDownloadStorageKey = 'dataset-download-jobs-v1';
let datasetDownloadPollTimer = null;
let datasetDownloadPolling = false;
const datasetDownloadTerminal = new Set(['completed', 'cancelled', 'error']);
const datasetDownloadAutoCloseMs = 5000;

function dismissDatasetDownloadJob(entry) {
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

function datasetDownloadBytes(value) {
  let size = Math.max(0, Number(value) || 0), unit = 0;
  const units = ['B', 'KB', 'MB', 'GB', 'TB'];
  while (size >= 1024 && unit < units.length - 1) { size /= 1024; unit++; }
  return `${size.toFixed(unit ? 1 : 0)} ${units[unit]}`;
}

function saveDatasetDownloadJobs() {
  try {
    sessionStorage.setItem(datasetDownloadStorageKey, JSON.stringify([...datasetDownloadJobs.values()].map(entry => ({
      job: entry.job, filenames: entry.filenames, single: entry.single, downloadStarted: entry.downloadStarted, expired: entry.expired,
    }))));
  } catch (_) { /* Storage may be unavailable in private browsing. */ }
}

function renderDatasetDownloadJob(entry) {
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

function launchDatasetDownload(entry, force = false) {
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

function acceptDatasetDownloadJob(job, metadata = {}) {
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

function scheduleDatasetDownloadPolling(delay = 500) {
  if (datasetDownloadPollTimer !== null || typeof setTimeout === 'undefined') return;
  if (![...datasetDownloadJobs.values()].some(entry => !datasetDownloadTerminal.has(entry.job.state))) return;
  datasetDownloadPollTimer = setTimeout(() => {
    datasetDownloadPollTimer = null; pollDatasetDownloadJobs();
  }, delay);
}

async function pollDatasetDownloadJobs() {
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

async function startDatasetDownload(filenames, single = false) {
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

async function retryDatasetDownload(entry) {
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

async function cancelDatasetDownload(entry) {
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

async function restoreDatasetDownloadJobs() {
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

// --- modules/dataset_selection.js ---
function updateSelectedDatasetCount() {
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

function initDatasetMarqueeSelection() {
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

// --- modules/dataset_info.js ---
const DATASET_QUALITY_LABELS = {good: '合格', review: '待复查', discard: '废弃'};

function isLeRobotDataset(file) {
  return String(file.format || '').toLowerCase().startsWith('lerobot');
}

function datasetFormatBadge(file) {
  if (isLeRobotDataset(file)) return 'LeRobot';
  if (file.format === 'CAPTURE_BUNDLE') {
    const hasMkv = Boolean(file.has_depth_mkv)
      || (Array.isArray(file.videos) && file.videos.some(v => String(v.path || '').endsWith('.mkv')));
    return hasMkv ? 'MCAP＋MP4＋MKV' : 'MCAP＋MP4';
  }
  return file.format || 'MCAP';
}

function formatDaggerSummary(file) {
  if (!file?.is_dagger) return '';
  const count = Number(file.dagger_takeover_count || 0);
  const sec = Number(file.dagger_takeover_sec || 0);
  return count > 0 ? `DAgger（${count} 次接管，共 ${sec.toFixed(1)}s）` : 'DAgger（0 次接管）';
}

function createDaggerBadge(file) {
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

function datasetIdentifier(file) {
  return file.id || file.filename;
}

async function fetchDatasetDetails(file) {
  const result = await api(`/api/recordings?format=${encodeURIComponent(datasetFormat)}&identifier=${encodeURIComponent(datasetIdentifier(file))}`);
  return result.files?.[0] || file;
}

function datasetSummaryValues(file) {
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

function renderDatasetVideos(file) {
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

// --- modules/dataset_filters.js ---
const datasetFilters = {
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

function datasetRobotValue(file) {
  return String(file.profile_display_name || file.profile_id || file.robot_name || '').trim();
}

function datasetRobotFilterKey(file) {
  return datasetRobotValue(file) || '__unknown__';
}

const datasetBeijingTimeFormatter = new Intl.DateTimeFormat('en-GB', {
  timeZone: 'Asia/Shanghai', hourCycle: 'h23',
  year: 'numeric', month: '2-digit', day: '2-digit',
  hour: '2-digit', minute: '2-digit', second: '2-digit',
});

function formatDatasetCreatedAt(file) {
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

function datasetFileTimestampMs(file) {
  const ts = Number(file.timestamp);
  if (Number.isFinite(ts) && ts > 0) return ts * 1000;
  const raw = file.created_at || file.modified_at;
  if (!raw) return 0;
  const parsed = Date.parse(String(raw).replace(' ', 'T'));
  return Number.isFinite(parsed) ? parsed : 0;
}

function localDateKey(ms) {
  if (!ms) return '';
  const date = new Date(ms);
  const year = date.getFullYear();
  const month = String(date.getMonth() + 1).padStart(2, '0');
  const day = String(date.getDate()).padStart(2, '0');
  return `${year}-${month}-${day}`;
}

function hasActiveDatasetFilters(filters = datasetFilters) {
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

function filterAndSortDatasets(files, filters = datasetFilters, nowMs = Date.now()) {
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

function syncDatasetFilterControls() {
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

function syncDatasetFilterOptions(files) {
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

// --- modules/datasets.js ---
// Keep the existing dataset API available to the main dashboard and extensions.

let datasetsData = { files: [] };
let datasetLoading = false;
let datasetReloadQueued = false;
let datasetPollTimer = null;
const ACTIVE_DATASET_EXPORT_STATES = new Set(['pending', 'queued', 'running', 'exporting', 'paused', 'draining']);
const datasetFormatLabels = {mcap: 'MCAP', lerobot: 'LeRobot', bundle: 'MCAP＋MP4＋MKV'};
const DATASET_PRESET_TAGS = ['高质量', '待复查', 'DAgger', '测试', '异常'];
let datasetEditTags = [];
let currentEditDataset = null;
let currentDetailDataset = null;
let batchEditTargets = [];

function datasetPageVisible() {
  return typeof location !== 'undefined' && location.hash === '#datasets' && document.visibilityState === 'visible';
}

function updateDatasetPolling(page) {
  if (datasetPollTimer !== null) clearTimeout(datasetPollTimer);
  datasetPollTimer = null;
  if (page !== 'datasets' || document.visibilityState !== 'visible') return;
  loadDatasets();
}

function scheduleDatasetPolling(files, failed=false) {
  if (datasetPollTimer !== null) clearTimeout(datasetPollTimer);
  datasetPollTimer = null;
  if (!datasetPageVisible()) return;
  const busy = files.some(file => file.is_current || ACTIVE_DATASET_EXPORT_STATES.has(file.export_state) || file.inspection_pending);
  datasetPollTimer = setTimeout(() => {
    datasetPollTimer = null;
    if (datasetPageVisible()) loadDatasets();
  }, failed ? 5000 : busy ? 2000 : 30000);
}

function renderDatasetFormatTabs(counts={}) {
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

function resetDatasetFilters() {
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

function updateDatasetEntryInCache(previousId, item) {
  if (!item || !Array.isArray(datasetsData.files)) return;
  const idx = datasetsData.files.findIndex(entry => datasetIdentifier(entry) === previousId);
  if (idx >= 0) {
    datasetsData.files[idx] = { ...datasetsData.files[idx], ...item };
  }
}

async function toggleDatasetMark(file) {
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

function parseTagList(raw) {
  return String(raw || '')
    .split(/[,，\n]+/)
    .map(item => item.trim())
    .filter(Boolean);
}

function populateDatasetDatalists() {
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

function renderDatasetEditTagChips() {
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

function addDatasetEditTags(raw) {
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

function openDatasetEditDialog(file) {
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
  openSafeDialog(dialog);
}

async function saveDatasetEdit(event) {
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
    closeSafeDialog(dialog);
    toast(res.renamed ? `已重命名并更新：${res.item?.filename || newFilename}` : `已保存数据集信息：${res.item?.filename || newFilename}`);
    await loadDatasets();
  } catch (error) {
    if (errorBox) errorBox.textContent = error.message;
    toast(`保存失败：${error.message}`, true);
  } finally {
    if (submitBtn) submitBtn.disabled = false;
  }
}

function openDatasetBatchEditDialog() {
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
  openSafeDialog(dialog);
}

async function saveDatasetBatchEdit(event) {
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
    closeSafeDialog(dialog);
    toast(`已批量更新 ${okCount} 个数据集${failCount ? `，失败 ${failCount} 个` : ''}`, failCount > 0 && okCount === 0);
    await loadDatasets();
  } catch (error) {
    if (errorBox) errorBox.textContent = error.message;
    toast(`批量修改失败：${error.message}`, true);
  } finally {
    if (submitBtn) submitBtn.disabled = false;
  }
}

function renderDatasetTable(preservedSelected = null) {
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
    const isExportBackedEntry = (isLeRobotDataset(file) || file.format === 'CAPTURE_BUNDLE') && datasetUnavailable(file);
    const isPackingBundle = file.format === 'CAPTURE_BUNDLE' && isExportBackedEntry && !['error', 'failed'].includes(file.export_state);
    msgCountCell.textContent = isLeRobotDataset(file) ? `${Number(file.frames ?? file.total_frames ?? 0).toLocaleString()} 帧 · ${file.total_episodes || 0} episode` : file.message_count ? `${file.message_count.toLocaleString()} 条` : (isPackingBundle ? '打包中…' : file.is_current ? '录制中…' : file.inspection_pending ? '分析中…' : '--');

    const topicsCell = document.createElement('td');
    topicsCell.style.fontSize = '12px';
    if (isLeRobotDataset(file)) {
      topicsCell.textContent = `${file.camera_count || 0} 路相机 · ${file.fps || 0} FPS`;
    } else if (file.topic_count) {
      topicsCell.textContent = `${file.topic_count} 个话题 (${file.avg_rate_hz || 0} Hz)`;
    } else {
      topicsCell.textContent = isPackingBundle ? '打包中…' : file.is_current ? '录制中…' : file.inspection_pending ? '分析中…' : '--';
    }

    const timeCell = document.createElement('td');
    timeCell.style.fontSize = '12px';
    timeCell.textContent = formatDatasetCreatedAt(file);

    const statusCell = document.createElement('td');
    if (isExportBackedEntry) {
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

    const isFailedExport = ['error', 'failed'].includes(file.export_state) && !file.is_current;
    const deleteBlocked = datasetUnavailable(file) && !isFailedExport;
    const deleteBtn = document.createElement('button');
    deleteBtn.className = 'danger btn-sm';
    deleteBtn.textContent = '删除';
    deleteBtn.disabled = deleteBlocked;
    deleteBtn.onclick = async () => {
      if (datasetUnavailable(file) && !(['error', 'failed'].includes(file.export_state) && !file.is_current)) return;
      const confirmed = await openSafeConfirmDialog(
        `确认删除数据集 “${file.filename}”${isLeRobotDataset(file) ? ' 及其全部视频和数据' : ''}？`,
        { title: '确认删除数据集', confirmLabel: '确认删除', danger: true },
      );
      if (!confirmed) return;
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

async function loadDatasets(options = {}) {
  const body = $('#datasetRows');
  const summary = $('#datasetsSummary');
  if (!body) return;
  if (datasetLoading) {
    if (options && options.queueIfBusy) datasetReloadQueued = true;
    return;
  }
  datasetLoading = true;
  datasetReloadQueued = false;
  const requestedFormat = datasetFormat;
  try {
    const nextData = await api(`/api/recordings?format=${encodeURIComponent(requestedFormat)}&compact=1`);
    if (requestedFormat !== datasetFormat) {
      datasetReloadQueued = true;
      return;
    }
    datasetsData = nextData;
    renderDatasetFormatTabs(datasetsData.format_counts);
    syncDatasetFilterOptions(datasetsData.files || []);
    renderDatasetTable();
  } catch (error) {
    if (summary) summary.textContent = `读取数据集列表失败: ${error.message}`;
    toast(`加载数据集失败：${error.message}`, true);
  } finally {
    datasetLoading = false;
    if (datasetReloadQueued) {
      datasetReloadQueued = false;
      void loadDatasets();
    } else {
      scheduleDatasetPolling(datasetsData.files || [], Boolean(summary?.textContent?.startsWith('读取数据集列表失败')));
    }
  }
}

function showDatasetDetails(file) {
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
  openSafeDialog(dialog);
}

function openStartReplayDialog(file) {
  if (isLeRobotDataset(file)) return;
  const dialog = $('#startReplayDialog');
  if (!dialog) return;
  $('#startReplayFilename').value = file.filename;
  const profileLabel = file.profile_display_name || file.profile_id || '未知（旧数据）';
  $('#startReplayMeta').textContent = `数据集：${file.filename} · 机器人：${profileLabel} · 时长 ${file.duration_human || '--'} · ${(file.message_count || 0).toLocaleString()} 条消息`;
  openSafeDialog(dialog);
}

// --- modules/simulation.js ---
let simulationView=null;
let simulationViewAbort=null;
let simulationViewGeneration=0;
async function toggleSimulationView() {
  const enabled=$('#simulationViewEnabled').checked;
  const generation=++simulationViewGeneration;
  simulationViewAbort?.abort();simulationViewAbort=null;
  simulationView?.dispose();simulationView=null;
  $('#simulationView').hidden=!enabled;
  if(!enabled){$('#simulationViewStatus').textContent='三维视图已关闭';return;}
  $('#simulationViewStatus').textContent='正在加载三维视图…';
  const controller=new AbortController();simulationViewAbort=controller;
  try {
    const module=await import('/static/simulation_viewer.js?v=1');
    if(controller.signal.aborted||generation!==simulationViewGeneration)return;
    simulationView=module.mountSimulationViewer({container:$('#simulationViewCanvas'),status:$('#simulationViewStatus'),signal:controller.signal,wsBridge:createSimulationWsBridge()});
    if(simulationLastState)simulationView.updateState(simulationLastState);
  } catch(error) {
    if(!controller.signal.aborted)$('#simulationViewStatus').textContent=`无法打开三维视图：${error.message}`;
  }
}
let simulationBusy=false;
let simulationActionError='';
let simulationLoadInFlightCount = 0;

async function loadSimulation({ background = false } = {}) {
  if (background && simulationLoadInFlightCount > 0) return;
  simulationLoadInFlightCount += 1;
  try {
    const opts = { _timeoutMs: 4000 };
    if (background) opts._background = true;
    const value=await api('/api/simulation', opts);
    setSimulationLastState(value);simulationView?.updateState(value);renderRuntimeDomain(value);
    const states={stopped:'已停止',starting:'启动中',running:'运行中',stopping:'停止中',failed:'启动失败 / 已退出'};
    if(!simulationBusy)$('#simulationState').textContent=states[value.state]||value.state;
    $('#simulationProfile').textContent=`运行模式：${value.runtime_mode==='teleop'?'真机遥操':'隔离仿真'} · 显示：${$('#simulationViewEnabled').checked?'网页三维已开启':'网页三维已关闭'} · ROS 域：${value.ros_domain_id??'—'} · 当前配置：${value.active_profile||'未选择'}${value.profile_id&&value.state!=='stopped'?` · 仿真模型：${value.profile_id}`:''}`;
    $('#simulationError').textContent=simulationActionError||value.error||value.unavailable_reason||'';
    $('#simulationLogs').textContent=value.logs.join('\n')||'暂无日志';
    const active=['starting','running','stopping'].includes(value.state);
    $('#startSimulation').disabled=simulationBusy||active||!value.available;
    $('#restartSimulation').disabled=simulationBusy||!value.available||value.state==='stopping';
    $('#stopSimulation').disabled=simulationBusy||!active;
  } catch(error) {
    renderRuntimeDomain(null);
    $('#simulationError').textContent=`无法读取仿真状态：${error.message}`;
    for(const id of ['startSimulation','restartSimulation','stopSimulation']) $('#'+id).disabled=true;
  } finally {
    simulationLoadInFlightCount = Math.max(0, simulationLoadInFlightCount - 1);
  }
}
async function simulationAction(action) {
  if(simulationBusy)return;
  simulationBusy=true;
  simulationActionError='';
  $('#simulationState').textContent=action==='stop'?'正在停止…':'正在提交启动请求…';
  $('#simulationError').textContent='';
  const controller=new AbortController();
  const timeout=setTimeout(()=>controller.abort(),30000);
  for(const id of ['startSimulation','restartSimulation','stopSimulation']) $('#'+id).disabled=true;
  try {
    if(action!=='stop') {
      const options={};
      $$('[data-path^="simulation."]').forEach(input=>{options[input.dataset.path.split('.')[1]]=input.checked;});
      options.headless=true;
      const headlessInput=$('[data-path="simulation.headless"]');
      if(headlessInput)headlessInput.checked=true;
      await api('/api/simulation/options',{method:'PUT',body:JSON.stringify(options),signal:controller.signal});
      if(config)config.simulation=cloneConfig(options);
      if(persistedConfig)persistedConfig.simulation=cloneConfig(options);
    }
    await api(`/api/simulation/${action}`,{method:'POST',signal:controller.signal});
    toast(action==='stop'?'仿真已停止，中间件继续运行':'正在启动当前机器人仿真，请查看运行状态');
  } catch(error) {
    simulationActionError=error.name==='AbortError'?'请求超过 30 秒，正在查询实际运行状态；请查看下方日志。':error.message;
    $('#simulationError').textContent=simulationActionError;
    toast(simulationActionError,true);
  }
  finally {clearTimeout(timeout);simulationBusy=false;await loadSimulation();}
}

function bindSimulationControls() {
  const resetSimulationView=()=>{
    $('#simulationViewEnabled').checked=false;
    toggleSimulationView();
  };
  $('#simulationViewEnabled').onchange=toggleSimulationView;
  resetSimulationView();
  if(typeof window!=='undefined') {
    window.addEventListener('pagehide',resetSimulationView);
    // Browsers can restore checkbox state after initialization or from BFCache.
    window.addEventListener('pageshow',resetSimulationView);
  }
  for(const [id,action] of [['startSimulation','start'],['restartSimulation','restart'],['stopSimulation','stop']]) {
    $('#'+id).onclick=()=>simulationAction(action);
  }
}

// --- modules/main.js ---
function route() {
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


function renderPrecheckWarningDialog(precheck, onForceStart) {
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

async function init() {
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
