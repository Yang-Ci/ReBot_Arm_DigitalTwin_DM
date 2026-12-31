(function () {
  'use strict';

  const storageKey = 'rebotarm.dm.customPoses.v1';
  const scale = joint => joint.unit === 'm' ? 1000 : 180 / Math.PI;
  const unit = joint => joint.unit === 'm' ? ' mm' : '°';
  const nameKey = name => name.trim().normalize('NFKC').toLowerCase();

  // Keep the original precision of captured poses. Only a manual edit changes
  // the value in radians/metres to the number shown in degrees/millimetres.
  function fieldFor(joint, value) {
    const factor = scale(joint);
    const min = Math.ceil(joint.min * factor * 10 - 1e-8) / 10;
    const max = Math.floor(joint.max * factor * 10 + 1e-8) / 10;
    const display = Math.max(min, Math.min(max, Math.round(value * factor * 10) / 10));
    return { min, max, display, value, factor };
  }

  function validPose(pose, joints) {
    return typeof pose?.name === 'string' && pose.name.trim().length > 0 && pose.name.length <= 24 &&
      joints.every(({ name, min, max }) => {
        const value = pose.joints?.[name];
        return Number.isFinite(value) && value >= min && value <= max;
      });
  }

  function readPoses(raw, joints) {
    if (!raw) return [];
    const saved = JSON.parse(raw);
    if (!Array.isArray(saved)) throw new Error('Invalid pose list');
    return saved.filter(pose => validPose(pose, joints)).map(pose => ({
      name: pose.name,
      joints: Object.fromEntries(joints.map(({ name }) => [name, pose.joints[name]]))
    }));
  }

  window.createPoseLibrary = function (button, joints, capture, apply) {
    const t = window.rebotI18n.t;
    const get = id => document.getElementById(id);
    const dialog = get('pose-library');
    const browser = get('pose-browser');
    const editor = get('pose-editor');
    const confirm = get('pose-confirm');
    const message = get('pose-message');
    const name = get('pose-name');
    const list = get('saved-poses');
    let poses = [];
    let stored;
    let editing = -1;
    let fields = [];

    function notify(key, error = false, params) {
      if (params) delete message.dataset.i18n;
      else message.dataset.i18n = key;
      message.textContent = t(key, params);
      message.classList.toggle('error', error);
    }

    function show(panel, title) {
      for (const section of [browser, editor, confirm]) section.hidden = section !== panel;
      get('pose-title').dataset.i18n = title;
      get('pose-title').textContent = t(title);
      notify('poses.local');
      dialog.scrollTop = 0;
    }

    function read() {
      try {
        const raw = localStorage.getItem(storageKey);
        poses = readPoses(raw, joints);
        stored = raw;
        get('pose-add').disabled = false;
        return true;
      } catch {
        get('pose-add').disabled = true;
        notify('poses.storage', true);
        return false;
      }
    }

    function save(next) {
      try {
        if (localStorage.getItem(storageKey) !== stored) {
          refresh();
          return false;
        }
        const raw = JSON.stringify(next);
        localStorage.setItem(storageKey, raw);
        stored = raw;
      } catch {
        notify('poses.storage', true);
        return false;
      }
      poses = next;
      return true;
    }

    function loadFields(values) {
      const grid = get('pose-values');
      grid.replaceChildren();
      fields = joints.map((joint, i) => {
        const field = fieldFor(joint, values[joint.name]);
        const label = document.createElement('label');
        const code = 'J' + (i + 1);
        const heading = document.createElement('span');
        heading.textContent = code;
        heading.style.color = 'var(--joint-' + (i + 1) + ')';
        label.append(heading);
        if (joint.unit === 'm') {
          const description = document.createElement('span');
          description.dataset.i18n = 'poses.gripper';
          description.textContent = t('poses.gripper');
          label.append(description);
        }
        const input = document.createElement('input');
        input.type = 'number';
        input.inputMode = 'decimal';
        input.step = '0.1';
        input.min = field.min;
        input.max = field.max;
        input.value = field.display;
        input.required = true;
        input.name = joint.name;
        input.setAttribute('aria-label', t(joint.label) + ' (' + unit(joint).trim() + ')');
        input.title = field.min + unit(joint) + ' – ' + field.max + unit(joint);
        label.append(input, unit(joint));
        grid.append(label);
        return { ...field, input, joint, code };
      });
    }

    function edit(index) {
      editing = index;
      const pose = poses[index];
      show(editor, pose ? 'poses.edit' : 'poses.add');
      let n = poses.length + 1;
      while (poses.some(item => item.name === t('poses.default', { n }))) n++;
      name.value = pose ? pose.name : t('poses.default', { n });
      get('pose-delete').hidden = !pose;
      loadFields(pose ? pose.joints : capture());
      name.focus();
      name.select();
    }

    function browse() {
      editing = -1;
      show(browser, 'poses.library');
      list.replaceChildren();
      poses.forEach((pose, index) => {
        const row = document.createElement('li');
        const editButton = document.createElement('button');
        editButton.type = 'button';
        editButton.className = 'pose-entry';
        editButton.title = t('poses.edit');
        editButton.setAttribute('aria-label', t('poses.edit') + ' · ' + pose.name);
        const title = document.createElement('strong');
        title.textContent = pose.name;
        const summary = document.createElement('span');
        summary.textContent = joints.map(joint =>
          fieldFor(joint, pose.joints[joint.name]).display + unit(joint)
        ).join('  ');
        editButton.append(title, summary);
        editButton.addEventListener('click', () => edit(index));
        const run = document.createElement('button');
        run.type = 'button';
        run.className = 'pose-apply';
        run.dataset.i18n = 'poses.run';
        run.textContent = t('poses.run');
        run.setAttribute('aria-label', t('poses.run') + ' · ' + pose.name);
        run.addEventListener('click', () => {
          if (!validPose(pose, joints)) return notify('poses.invalid', true);
          if (button.disabled || window.reBotControlMode?.is('motorbridge')) return;
          dialog.close();
          apply({ ...pose.joints }, pose.name);
        });
        row.append(editButton, run);
        list.append(row);
      });
      get('pose-add').focus({ preventScroll: true });
    }

    button.addEventListener('click', () => {
      dialog.showModal();
      if (!read()) {
        show(browser, 'poses.library');
        list.replaceChildren();
        notify('poses.storage', true);
      } else if (poses.length) browse();
      else edit(-1);
    });
    get('pose-close').addEventListener('click', () => dialog.close());
    get('pose-add').addEventListener('click', () => edit(-1));
    get('pose-cancel').addEventListener('click', () => poses.length ? browse() : dialog.close());
    get('pose-capture').addEventListener('click', () => {
      loadFields(capture());
      notify('poses.captured');
    });
    editor.addEventListener('submit', event => {
      event.preventDefault();
      const title = name.value.trim();
      if (!title || poses.some((pose, i) => i !== editing && nameKey(pose.name) === nameKey(title))) {
        notify(title ? 'poses.duplicate' : 'poses.empty', true);
        name.focus();
        return;
      }
      const values = {};
      for (const { input, joint, code, min, max, display, value, factor } of fields) {
        if (!input.validity.valid || !Number.isFinite(input.valueAsNumber)) {
          const key = input.validity.stepMismatch && input.valueAsNumber >= min && input.valueAsNumber <= max
            ? 'poses.precision' : 'poses.range';
          notify(key, true, { joint: code, min: min + unit(joint), max: max + unit(joint) });
          input.focus();
          return;
        }
        values[joint.name] = input.valueAsNumber === display ? value : input.valueAsNumber / factor;
      }
      const next = poses.slice();
      const pose = { name: title, joints: values };
      if (!validPose(pose, joints)) return notify('poses.invalid', true);
      next[editing < 0 ? next.length : editing] = pose;
      if (!save(next)) return;
      browse();
      notify('poses.saved', false, { name: title });
    });
    get('pose-delete').addEventListener('click', () => {
      show(confirm, 'poses.delete');
      get('pose-confirm-text').textContent = t('poses.confirm', { name: poses[editing].name });
      get('pose-keep').focus();
    });
    get('pose-keep').addEventListener('click', () => {
      show(editor, 'poses.edit');
      get('pose-delete').focus();
    });
    get('pose-remove').addEventListener('click', () => {
      if (!save(poses.filter((_, i) => i !== editing))) return;
      if (poses.length) browse();
      else dialog.close();
    });
    // Another tab may edit the same list. Preserve the draft, and never let a
    // shifted array index replace or delete a different saved pose.
    function refresh() {
      const previous = poses[editing];
      if (!read()) return;
      if (!browser.hidden) {
        if (poses.length) browse();
        else edit(-1);
      } else if (previous) {
        editing = poses.findIndex(pose => pose.name === previous.name &&
          joints.every(j => pose.joints[j.name] === previous.joints[j.name]));
        if (editing < 0) {
          show(editor, 'poses.add');
          get('pose-delete').hidden = true;
          notify('poses.conflict', true);
          return;
        }
      }
      notify('poses.changed');
    }
    window.addEventListener('storage', event => {
      if (dialog.open && (event.key === storageKey || event.key === null)) refresh();
    });
  };
})();
