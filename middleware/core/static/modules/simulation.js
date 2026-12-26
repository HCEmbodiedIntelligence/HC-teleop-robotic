import {
  $,
  $$,
  cloneConfig,
  config,
  persistedConfig,
  setSimulationLastState,
  simulationLastState,
} from './state.js';
import { api, toast } from './api.js';
import { createSimulationWsBridge } from './telemetry.js';
import { renderRuntimeDomain } from './config.js';

export let simulationView=null;
export let simulationViewAbort=null;
export let simulationViewGeneration=0;
export async function toggleSimulationView() {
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
export let simulationBusy=false;
export let simulationActionError='';
let simulationLoadInFlightCount = 0;

export async function loadSimulation({ background = false } = {}) {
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
export async function simulationAction(action) {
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

export function bindSimulationControls() {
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
