import { $, $$ } from './state.js';

export function updateSelectedDatasetCount() {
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

export function initDatasetMarqueeSelection() {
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
