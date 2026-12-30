import {
  $,
  beginControlMutation,
  closeSafeDialog,
  endControlMutation,
  openSafeDialog,
  setConfigActionInFlight,
  setText,
  ws,
  wsConnected,
} from './state.js';
import { connectWebSocket, isControlBusy, renderControlRuntime, syncControlBusyUi } from './telemetry.js';

export let authPromptPromise = null;

export function toast(message, error=false) {
  const el = $('#toast');
  el.textContent = message;
  el.className = error ? 'show error' : 'show';
  clearTimeout(toast.timer);
  toast.timer = setTimeout(() => el.className='', 3200);
}
if (typeof window !== 'undefined') {
  window.toast = toast;
}

export async function submitAuthToken(token) {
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

export function authenticateWithDialog() {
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

export async function ensureAuthenticated() {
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

export async function api(url, options={}) {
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

export function notifyConfigApplied(result,message) {
  renderControlRuntime(result.control_runtime);
  const runtime=result.control_runtime;
  if(runtime?.state==='running') {
    toast(`${message}；控制进程已同步重启。请重新使能，并松开再按 Grip 接管。${result.server_restart_required?'服务地址或配置目录变更仍需重启入口。':''}`);
  } else {
    toast(`${message}；${runtime?.state==='unmanaged'?'控制进程未托管，需手动重启遥操入口':runtime?.state==='stopped'?'控制进程未运行':'尚未确认控制进程生效'}`,true);
  }
}

export async function configAction(action) {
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
