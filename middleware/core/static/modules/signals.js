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

export function batch(fn) {
  batchDepth += 1;
  try {
    return fn();
  } finally {
    batchDepth -= 1;
    flushPending();
  }
}

export function signal(initialValue) {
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

export function computed(derive) {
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

export function effect(fn) {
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
