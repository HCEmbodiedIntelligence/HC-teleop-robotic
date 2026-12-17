import { bindStorageView, el, loadProviders, refreshStatus, state } from './model.js';
import { bindDashboard, renderAll } from './dashboard.js';
import {
  bindTargetEditor,
  handleTargetLoginReply,
  stopWebLoginPolling,
} from './target_editor.js';
import { bindOAuthDialog, handleOAuthReply, stopOAuthPolling } from './oauth.js';
import { bindUploadDialogs, openUploadDialog } from './uploads.js';

// Public hooks must be available as soon as the classic storage script is loaded.
bindStorageView(renderAll);

async function init() {
  if (!el('storageSettingsPanel')) return;
  await loadProviders();
  bindDashboard();
  bindTargetEditor();
  bindOAuthDialog();
  window.addEventListener('message', event => {
    if (event.origin !== window.location.origin) return;
    if (event.data?.type !== 'hc-storage-oauth') return;
    if (!handleTargetLoginReply(event)) handleOAuthReply(event);
  });
  bindUploadDialogs();

  await refreshStatus();

  // Poll faster while transfers are active, slower when idle
  const pollTimer = setInterval(() => {
    if (document.hidden) return;
    const activeJobs = (state.counts?.uploading || 0) + (state.counts?.queued || 0);
    const uploadsPage = el('uploads');
    if (activeJobs > 0 || (uploadsPage && !uploadsPage.classList.contains('hidden'))) {
      void refreshStatus();
    }
  }, 2000);
  window.addEventListener('pagehide', () => {
    clearInterval(pollTimer);
    stopWebLoginPolling();
    stopOAuthPolling();
  }, { once: true });
}

// Universal public hooks + compatibility shims for app.js recording/datasets integration
window.storageRefresh = refreshStatus;
window.storageUploadDatasets = items => openUploadDialog(items);
window.platformRecordingSelection = async () => ({ mode: 'local' });
window.platformRecordingStopped = () => { void refreshStatus(); };
window.platformRecordingStatus = () => {};
window.platformSyncLocalFormat = () => {};
window.platformRefreshRecords = () => { void refreshStatus(); };
window.platformUploadHistory = (id, name, fmt) => openUploadDialog([{ id, name: name || id, format: fmt || 'MCAP' }]);
window.platformUploadBatch = targets => openUploadDialog(
  (targets || []).map(t => ({ id: t.id || t.identity, name: t.name || t.id || t.identity, format: t.format || t.source_format || 'MCAP' }))
);

void init();
