const test = require('node:test');
const assert = require('node:assert/strict');
let JSDOM = null;
try { ({JSDOM} = require('jsdom')); } catch (_) {}
if (!JSDOM) {
  test('pr2 journald panel suite skipped when jsdom is not installed', {skip: 'jsdom not installed'}, () => {});
  return;
}
const diagnosticLogs = require('../middleware/core/static/diagnostic_logs.js');
const {
  mount,
  explainEntry,
  collapseEntries,
  watchBadge,
} = diagnosticLogs;

const response = body => ({ok: true, json: async () => body});
const settle = () => new Promise(resolve => setImmediate(resolve));

function makeJournalBody(entries, cursor = 's=j1;i=2') {
  return {
    available: true,
    allow_system_scopes: false,
    error: '',
    scope: 'hc',
    unit: '',
    priority: 'all',
    since: 'session',
    configured_units: ['hc-teleop.service'],
    configured_identifiers: ['hc-middleware', 'hc-control'],
    cursor,
    entries,
  };
}

test('notifySessionId does not cause 1 Hz journald request storm and respects journal auto-refresh', async () => {
  const dom = new JSDOM('<article id="logs"></article>');
  const doc = dom.window.document;
  Object.defineProperty(doc, 'hidden', {get: () => false});
  const root = doc.querySelector('#logs');
  root.getClientRects = () => [{}];

  let currentSession = 'alpha';
  const journalUrls = [];
  const sessionUrls = [];
  const timers = new Map();
  let timerId = 0;

  const panel = mount(root, {
    fetch: (url) => {
      const s = String(url);
      if (s === '/api/logs/sessions') {
        sessionUrls.push(s);
        return Promise.resolve(response({
          sessions: [
            {id: 'alpha', label: 'Alpha', current: currentSession === 'alpha'},
            {id: 'beta', label: 'Beta', current: currentSession === 'beta'},
            {id: 'gamma', label: 'Gamma', current: currentSession === 'gamma'},
          ],
          current_session_id: currentSession,
        }));
      }
      if (s.startsWith('/api/logs/journal?')) {
        journalUrls.push(s);
        return Promise.resolve(response(makeJournalBody([
          {
            cursor: 's=j1;i=1',
            time: '2026-12-28T03:00:00.000Z',
            level: 'info',
            priority: 6,
            unit: 'hc-teleop.service',
            identifier: 'hc-middleware',
            pid: 100,
            subsystem: 'middleware',
            source: 'journald:hc-middleware',
            kind: 'journald',
            message: 'journal line 1',
          },
        ], 's=j1;i=1')));
      }
      const parsed = new URL(s, 'http://localhost');
      return Promise.resolve(response({
        session_id: parsed.searchParams.get('session') || currentSession,
        entries: [],
        priority_entries: [],
        incidents: [],
        summary: [],
        cursor: 0,
        has_more: false,
      }));
    },
    setTimeout: (fn, ms) => { const id = ++timerId; timers.set(id, {fn, ms}); return id; },
    clearTimeout: id => timers.delete(id),
  });

  try {
    await settle();
    assert.equal(sessionUrls.length, 1);

    // Switch to journal tab.
    root.querySelector('.diagnostic-log-tab[data-level="journal"]').click();
    await settle();
    assert.equal(journalUrls.length, 1);

    // Repeated 1 Hz telemetry session notifications for a newly rotated session ('beta')
    // must refresh journald AT MOST ONCE (not on every tick).
    currentSession = 'beta';
    for (let i = 0; i < 8; i += 1) {
      panel.notifySessionId('beta');
      await settle();
    }
    assert.equal(journalUrls.length, 2, 'must refresh journald only once for session change');

    // Unchecking the journal toolbar auto-refresh control stops auto-refresh timers and
    // prevents further session notifications from hammering /api/logs/journal.
    const journalAuto = root.querySelector('[aria-label="自动刷新系统日志"]');
    assert.ok(journalAuto, 'journal toolbar must expose synced auto-refresh checkbox');
    assert.equal(journalAuto.checked, true);
    journalAuto.checked = false;
    journalAuto.dispatchEvent(new dom.window.Event('change'));
    await settle();
    assert.equal(root.querySelectorAll('input[type=checkbox]')[1].checked, false);
    assert.equal([...timers.values()].some(t => t.ms === 2000), false);

    currentSession = 'gamma';
    for (let i = 0; i < 5; i += 1) {
      panel.notifySessionId('gamma');
      await settle();
    }
    assert.equal(journalUrls.length, 2, 'must not poll journald when auto-refresh is off');

    // Switching back to structured logs must reload /api/logs/sessions and pick up 'gamma'.
    root.querySelector('.diagnostic-log-tab[data-level="all"]').click();
    await settle();
    assert.equal(sessionUrls.length, 2);
    assert.equal(panel.model.session, 'gamma');
  } finally {
    panel.dispose();
    dom.window.close();
  }
});

test('renderJournal preserves scrollTop and skips DOM rebuild when journal entries are unchanged', async () => {
  const dom = new JSDOM('<article id="logs"></article>');
  const doc = dom.window.document;
  Object.defineProperty(doc, 'hidden', {get: () => false});
  const root = doc.querySelector('#logs');
  root.getClientRects = () => [{}];

  let journalEntries = [
    {
      cursor: 's=j2;i=1',
      time: '2026-12-28T03:00:00.000Z',
      level: 'warning',
      priority: 4,
      unit: 'hc-teleop.service',
      identifier: 'hc-middleware',
      pid: 101,
      subsystem: 'middleware',
      source: 'journald:hc-middleware',
      kind: 'journald',
      message: 'first warning line',
    },
    {
      cursor: 's=j2;i=2',
      time: '2026-12-28T03:00:02.000Z',
      level: 'error',
      priority: 3,
      unit: 'hc-teleop.service',
      identifier: 'hc-control',
      pid: 102,
      subsystem: 'control',
      source: 'journald:hc-control',
      kind: 'journald',
      message: 'second error line',
    },
  ];

  const panel = mount(root, {
    fetch: (url) => {
      const s = String(url);
      if (s === '/api/logs/sessions') {
        return Promise.resolve(response({
          sessions: [{id: 'alpha', label: 'Alpha', current: true}],
          current_session_id: 'alpha',
        }));
      }
      if (s.startsWith('/api/logs/journal?')) {
        return Promise.resolve(response(makeJournalBody(
          journalEntries.map(e => ({...e})),
          journalEntries[journalEntries.length - 1].cursor
        )));
      }
      return Promise.resolve(response({
        session_id: 'alpha',
        entries: [],
        priority_entries: [],
        incidents: [],
        summary: [],
        cursor: 0,
        has_more: false,
      }));
    },
    setTimeout: () => 1,
    clearTimeout: () => {},
  });

  try {
    await settle();
    root.querySelector('.diagnostic-log-tab[data-level="journal"]').click();
    await settle();

    const list = root.querySelector('.diagnostic-log-list');
    assert.equal(list.children.length, 2);
    const firstNodeBefore = list.firstElementChild;
    list.scrollTop = 240;

    // Refresh with identical entries: DOM nodes must NOT be rebuilt and scrollTop must persist.
    await panel.refresh();
    assert.equal(list.firstElementChild, firstNodeBefore, 'unchanged poll must keep existing DOM nodes');
    assert.equal(list.scrollTop, 240, 'unchanged poll must preserve scrollTop');

    // Refresh with a new entry appended: DOM updates, scrollTop still preserved for same view.
    journalEntries = [
      ...journalEntries,
      {
        cursor: 's=j2;i=3',
        time: '2026-12-28T03:00:05.000Z',
        level: 'error',
        priority: 3,
        unit: 'hc-teleop.service',
        identifier: 'hc-control',
        pid: 102,
        subsystem: 'control',
        source: 'journald:hc-control',
        kind: 'journald',
        message: 'third error line',
      },
    ];
    await panel.refresh();
    assert.equal(list.children.length, 3);
    assert.equal(list.scrollTop, 240, 'updated poll on same filter must preserve scrollTop');

    // Changing journal scope resets scrollTop cleanly to 0.
    const scope = root.querySelector('[aria-label="系统日志范围"]');
    scope.value = 'unit:hc-middleware';
    scope.dispatchEvent(new dom.window.Event('change'));
    await settle();
    assert.equal(list.scrollTop, 0);
  } finally {
    panel.dispose();
    dom.window.close();
  }
});

test('distinct explanations in the same subsystem stay separate in the log panel', () => {
  const samples = [
    {kind: 'control_rejection', message: 'ik rejected target pose'},
    {kind: 'recording_failed', message: 'disk full while writing mcap'},
    {kind: 'log', message: 'SLAM init localization failed on startup'},
    {kind: 'safety_stop', message: 'dashboard emergency stop'},
    {kind: 'safety_stop', message: 'middleware startup'},
  ];
  const keys = samples.map(s => {
    const res = explainEntry(s);
    assert.ok(res, `expected explanation for ${s.message}`);
    assert.equal(typeof res.groupKey, 'string');
    assert.ok(res.groupKey.length > 0, `groupKey must be non-empty for ${s.message}`);
    return res.groupKey;
  });
  assert.equal(new Set(keys).size, samples.length, 'all 5 branches must have distinct groupKeys');

  const groups = collapseEntries(samples.map((sample, id) => ({
    ...sample, id, level: 'error', subsystem: 'control', source: 'control',
  })));
  assert.equal(groups.length, samples.length);
});

test('notifySessionId self-heals after failed fetch with auto-refresh off and handles alpha->beta->alpha on journal tab', async () => {
  const dom = new JSDOM('<article id="logs"></article>');
  const doc = dom.window.document;
  Object.defineProperty(doc, 'hidden', {get: () => false});
  const root = doc.querySelector('#logs');
  root.getClientRects = () => [{}];

  let currentSession = 'alpha';
  let failSessionsOnce = false;
  let sessionFetches = 0;
  let journalFetches = 0;

  const panel = mount(root, {
    fetch: (url) => {
      const s = String(url);
      if (s === '/api/logs/sessions') {
        sessionFetches += 1;
        if (failSessionsOnce) {
          failSessionsOnce = false;
          return Promise.reject(new Error('502 restarting'));
        }
        return Promise.resolve(response({
          sessions: [
            {id: 'alpha', label: 'Alpha', current: currentSession === 'alpha'},
            {id: 'beta', label: 'Beta', current: currentSession === 'beta'},
          ],
          current_session_id: currentSession,
        }));
      }
      if (s.startsWith('/api/logs/journal?')) {
        journalFetches += 1;
        return Promise.resolve(response(makeJournalBody([], 's=j3;i=1')));
      }
      return Promise.resolve(response({
        session_id: currentSession,
        entries: [],
        priority_entries: [],
        incidents: [],
        summary: [],
        cursor: 0,
        has_more: false,
      }));
    },
    setTimeout: () => 1,
    clearTimeout: () => {},
  });

  try {
    await settle();
    // Turn off auto-refresh on logs tab, fail once during restart to beta, then retry notifySessionId('beta').
    const autoCheck = root.querySelectorAll('input[type=checkbox]')[1];
    autoCheck.checked = false;
    autoCheck.dispatchEvent(new dom.window.Event('change'));
    await settle();

    currentSession = 'beta';
    failSessionsOnce = true;
    const beforeFail = sessionFetches;
    panel.notifySessionId('beta');
    await settle();
    assert.equal(sessionFetches, beforeFail + 1);

    // Must NOT drop subsequent notifySessionId('beta') after earlier fetch failed!
    panel.notifySessionId('beta');
    await settle();
    assert.equal(sessionFetches, beforeFail + 2);
    assert.equal(panel.model.session, 'beta');

    // Re-enable auto-refresh, switch to journal tab, verify beta->alpha->beta triggers journal refresh on each change.
    autoCheck.checked = true;
    autoCheck.dispatchEvent(new dom.window.Event('change'));
    await settle();
    root.querySelector('.diagnostic-log-tab[data-level="journal"]').click();
    await settle();
    const j0 = journalFetches;
    panel.notifySessionId('alpha');
    await settle();
    assert.equal(journalFetches, j0 + 1);
    panel.notifySessionId('beta');
    await settle();
    assert.equal(journalFetches, j0 + 2);
  } finally {
    panel.dispose();
    dom.window.close();
  }
});

test('the log badge ignores out-of-order sessions and follows authoritative status changes', async () => {
  const dom = new JSDOM('<nav><a href="#logs"></a></nav>', {pretendToBeVisual: true});
  const link = dom.window.document.querySelector('a');
  const original = global.setTimeout;
  const notifications = [];
  const previousPanel = diagnosticLogs.panel;
  diagnosticLogs.panel = {notifySessionId: id => notifications.push(id)};
  let tick;
  global.setTimeout = (fn, ms) => ms === 1234 ? (tick = fn) : original(fn, ms);
  let watcher;
  let next;
  const payload = (id, start, count) => ({
    session_id: id, session_started_at: start,
    summary: [{subsystem: 'control', recent_errors: count}],
  });
  try {
    next = payload('s2', 2000, 2);
    watcher = watchBadge(link, {interval: 1234, fetch: async () => response(next)});
    await settle();
    assert.equal(watcher.badge.textContent, '2');
    next = payload('s1', 1000, 5);
    await tick();
    assert.equal(watcher.badge.textContent, '2');
    next = payload('s2', 2000, 3);
    await tick();
    assert.equal(watcher.badge.textContent, '3');
    watcher.notifySessionId('s1', 1000);
    assert.equal(watcher.badge.hidden, true);
    next = payload('s1', 1000, 1);
    await tick();
    assert.equal(watcher.badge.textContent, '1');
    next = payload('s2', 2000, 7);
    await tick();
    assert.equal(watcher.badge.textContent, '1');
    assert.deepEqual(notifications, ['s2'], 'the first poll notifies the panel, stale and repeated sessions do not');
    next = payload('s3', 3000, 4);
    await tick();
    assert.deepEqual(notifications, ['s2', 's3']);
  } finally {
    diagnosticLogs.panel = previousPanel;
    watcher?.dispose();
    global.setTimeout = original;
    dom.window.close();
  }
});
