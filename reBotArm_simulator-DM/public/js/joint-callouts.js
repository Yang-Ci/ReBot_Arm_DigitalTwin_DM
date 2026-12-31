(function () {
  'use strict';

  const t = window.rebotI18n.t;
  const svgNS = 'http://www.w3.org/2000/svg';

  // Each joint owns a single native range.
  window.createJointCallouts = function (root, joints, onEdit) {
    const guides = document.getElementById('toggle-guides');
    const showJoints = document.getElementById('toggle-joints');
    const lines = document.createElementNS(svgNS, 'svg');
    lines.setAttribute('aria-hidden', 'true');
    const banks = ['left', 'right'].map(side => {
      const bank = document.createElement('div');
      bank.className = 'joint-bank ' + side;
      return bank;
    });
    root.append(lines, ...banks);
    const items = new Map();
    let active = null;
    let pinned = false;
    let dragging = null;
    let targets = null;
    let allGuides = false;
    let dirty = true;
    let width, height;

    function open(item) {
      if (item === active || dragging !== null) return;
      if (active) {
        active.button.setAttribute('aria-expanded', 'false');
        active.body.hidden = true;
        active.card.classList.remove('is-open');
      }
      active = item;
      pinned = false;
      if (active) {
        active.button.setAttribute('aria-expanded', 'true');
        active.body.hidden = false;
        active.card.classList.add('is-open');
      }
      dirty = true;
    }

    for (const [index, joint] of joints.entries()) {
      const left = index < 3;
      const card = document.createElement('div');
      card.className = 'joint-control';
      card.dataset.joint = joint.name;
      const color = 'var(--joint-' + (index + 1) + ')';
      card.style.setProperty('--joint-color', color);
      card.innerHTML = '<button type="button" class="joint-head" aria-expanded="false">' +
        '<span class="joint-name"></span><span class="joint-description"></span>' +
        '<strong class="joint-value"></strong></button>' +
        '<div class="joint-body" hidden><input type="range" step="0.1">' +
        '<div class="joint-scale"><span></span><span class="joint-target"></span><span></span></div></div>';
      const button = card.querySelector('button');
      const body = card.querySelector('.joint-body');
      const range = card.querySelector('input');
      const label = card.querySelector('.joint-value');
      const target = card.querySelector('.joint-target');
      range.id = joint.name;
      label.id = joint.name + '-value';
      body.id = joint.name + '-editor';
      button.setAttribute('aria-controls', body.id);
      card.querySelector('.joint-name').textContent = 'J' + (index + 1);
      const trace = document.createElementNS(svgNS, 'g');
      const line = document.createElementNS(svgNS, 'line');
      const dot = document.createElementNS(svgNS, 'circle');
      dot.setAttribute('r', '3.5');
      trace.style.color = color;
      trace.setAttribute('visibility', 'hidden');
      trace.append(line, dot);
      lines.append(trace);
      const scale = joint.unit === 'm' ? 1000 : 180 / Math.PI;
      const suffix = joint.unit === 'm' ? ' mm' : '°';
      const format = value => (Math.abs(value) < 0.05 ? 0 : value).toFixed(1) + suffix;
      const item = { card, button, body, range, label, target, joint, scale, suffix, format,
        left, trace, line, dot };
      items.set(joint.name, item);
      banks[left ? 0 : 1].append(card);

      for (const event of ['input', 'change']) {
        range.addEventListener(event, () => {
          const value = range.valueAsNumber / scale;
          if (!Number.isFinite(value)) return;
          onEdit(joint.name, value, event === 'input' ? 'input' : 'commit');
          renderTarget(item);
        });
      }
      // Keep the slider under the pointer until the native change event fires,
      // including a release outside the card or over another joint.
      range.addEventListener('pointerdown', event => {
        if (event.isPrimary && event.button === 0) dragging = event.pointerId;
      });
      card.addEventListener('pointerenter', event => {
        if (event.pointerType === 'mouse' && !event.buttons && !pinned && !active?.card.querySelector(':focus-visible')) open(item);
      });
      card.addEventListener('pointerleave', event => {
        if (event.pointerType !== 'mouse' || item !== active || card.querySelector(':focus-visible')) return;
        // On a narrow viewer the editor sits above the model, away from its
        // button. Allow the pointer to cross the gap to the range.
        if (getComputedStyle(body).position !== 'absolute') open(null);
      });
      button.addEventListener('click', event => {
        if (event.pointerType === 'mouse' && item === active && !pinned) {
          // A click keeps a detached editor open while crossing other joints.
          pinned = getComputedStyle(body).position === 'absolute';
          return;
        }
        open(active === item ? null : item);
      });
      card.addEventListener('focusout', event => {
        if (event.relatedTarget && !card.contains(event.relatedTarget) && item === active) open(null);
      });
    }

    const release = event => {
      if (dragging === event.pointerId) dragging = null;
    };
    window.addEventListener('pointerup', release);
    window.addEventListener('pointercancel', release);
    window.addEventListener('blur', () => { dragging = null; open(null); });
    document.addEventListener('pointerdown', event => {
      if (active && !active.card.contains(event.target)) open(null);
    });
    document.addEventListener('keydown', event => {
      if (event.key !== 'Escape' || !active) return;
      if (active.card.contains(event.target)) active.button.focus({ preventScroll: true });
      open(null);
    });
    window.addEventListener('rebot-control-mode-change', () => open(null));
    guides.addEventListener('click', () => {
      allGuides = !allGuides;
      guides.setAttribute('aria-pressed', String(allGuides));
      dirty = true;
    });
    showJoints.addEventListener('change', () => {
      open(null);
      root.hidden = !showJoints.checked;
      guides.disabled = root.hidden;
      dirty = true;
    });

    function renderTarget(item) {
      const { target, range, format, joint, scale } = item;
      const requested = targets?.[joint.name];
      const value = Number.isFinite(requested) ? requested * scale : range.valueAsNumber;
      const text = t('joint.target') + ' ' + format(value);
      if (target.textContent !== text) target.textContent = text;
      if (item.lastValue === range.value) return;
      item.lastValue = range.value;
      range.setAttribute('aria-valuetext', format(range.valueAsNumber));
      const progress = (range.valueAsNumber - range.min) / (range.max - range.min);
      range.style.setProperty('--progress', (progress * 100).toFixed(2) + '%');
    }

    function update(name, actual, preserve) {
      const item = items.get(name);
      const { range, scale, format, label } = item;
      const text = format(actual * scale);
      if (label.textContent !== text) label.textContent = text;
      if (!preserve && !(dragging !== null && item === active)) range.value = (actual * scale).toFixed(1);
      renderTarget(item);
    }

    function refresh() {
      for (const item of items.values()) {
        const { joint, scale, suffix, range, card, button, target } = item;
        const label = t(joint.label);
        item.body.dataset.label = label;
        card.querySelector('.joint-description').textContent = label.replace(/^J\d+\s*/, '');
        button.setAttribute('aria-label', label);
        button.setAttribute('aria-describedby', item.label.id);
        range.setAttribute('aria-label', label + ' · ' + t('joint.target'));
        // Round inward so the displayed bounds never request an angle beyond
        // the URDF. A tenth-degree step also keeps zero on the native grid.
        range.min = Math.ceil(joint.min * scale * 10) / 10;
        range.max = Math.floor(joint.max * scale * 10) / 10;
        item.lastValue = null;
        target.previousElementSibling.textContent = range.min + suffix;
        target.nextElementSibling.textContent = range.max + suffix;
        renderTarget(item);
      }
      dirty = true;
    }
    refresh();
    for (const { joint } of items.values()) update(joint.name, joint.home);
    window.rebotI18n.onLangChange(refresh);

    // The banks stay fixed during camera motion. Read their layout only after
    // they move, never on every animation frame.
    const observer = new ResizeObserver(() => { dirty = true; });
    observer.observe(root);
    banks.forEach(bank => observer.observe(bank));
    const point = new THREE.Vector3();
    function layout(camera) {
      if (root.hidden || (!dirty && !active && !allGuides) || window.reBotControlMode?.is('motorbridge')) return;
      if (dirty) {
        const bounds = root.getBoundingClientRect();
        width = bounds.width;
        height = bounds.height;
        if (!width || !height) return;
        for (const item of items.values()) {
          const rect = item.card.getBoundingClientRect();
          // Anchor the dash pattern to the joint as the slider expands.
          item.line.setAttribute('x2', (item.left ? rect.right : rect.left) - bounds.left);
          item.line.setAttribute('y2', rect.top + rect.height / 2 - bounds.top);
          item.last = '';
          item.trace.setAttribute('visibility', 'hidden');
        }
        dirty = false;
      }
      for (const item of items.values()) {
        if ((!allGuides && item !== active) || !item.anchor) continue;
        point.setFromMatrixPosition(item.anchor.matrixWorld).project(camera);
        const visible = Math.max(Math.abs(point.x), Math.abs(point.y), Math.abs(point.z)) <= 1;
        const x = ((point.x + 1) * width / 2).toFixed(1);
        const y = ((1 - point.y) * height / 2).toFixed(1);
        const next = visible ? x + ',' + y : '';
        if (next === item.last) continue;
        item.last = next;
        item.trace.setAttribute('visibility', visible ? 'visible' : 'hidden');
        if (!visible) continue;
        item.line.setAttribute('x1', x);
        item.line.setAttribute('y1', y);
        item.dot.setAttribute('cx', x);
        item.dot.setAttribute('cy', y);
      }
    }

    return {
      update, layout,
      setTargets(angles) {
        if (!targets && !angles) return;
        targets = angles;
        for (const item of items.values()) renderTarget(item);
      },
      attach(robot, tcp) {
        for (const [name, item] of items) {
          item.anchor = name === 'gripper' ? tcp : robot.joints[name];
        }
        refresh();
      }
    };
  };
})();
