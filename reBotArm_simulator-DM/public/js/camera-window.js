// A docked preview sits above the left joints, or below the scene on phones.
(function () {
  const panel = document.getElementById('camera-window');
  const grip = document.getElementById('camera-grip');
  const header = document.querySelector('.top-hud');
  const home = document.getElementById('camera-home');
  const viewport = document.getElementById('viewport');
  let position = null;
  let drag = null;

  function place() {
    panel.classList.toggle('floating', Boolean(position));
    const inline = getComputedStyle(panel).position === 'static';
    const besideJoints = !position && !inline && !panel.hidden;
    viewport.style.setProperty('--camera-space', besideJoints ? panel.offsetHeight + 36 + 'px' : '0px');
    if (panel.hidden || inline) return;
    const anchor = header.getBoundingClientRect();
    const target = position || { x: anchor.left + 16, y: anchor.bottom + 16 };
    const x = Math.max(6, Math.min(target.x, document.documentElement.clientWidth - panel.offsetWidth - 6));
    const y = Math.max(6, Math.min(target.y, window.innerHeight - panel.offsetHeight - 6));
    panel.style.left = x + 'px';
    panel.style.top = y + 'px';
    if (position) position = { x, y };
  }

  function endDrag() {
    if (!drag) return;
    const { id } = drag;
    drag = null;
    if (grip.hasPointerCapture(id)) grip.releasePointerCapture(id);
  }

  function dock() {
    endDrag();
    position = null;
    place();
  }

  grip.addEventListener('pointerdown', event => {
    if (drag || event.button !== 0 || !event.isPrimary) return;
    const bounds = panel.getBoundingClientRect();
    drag = { id: event.pointerId, x: event.clientX - bounds.left, y: event.clientY - bounds.top };
    grip.setPointerCapture(event.pointerId);
  });
  grip.addEventListener('pointermove', event => {
    if (drag?.id !== event.pointerId) return;
    position = { x: event.clientX - drag.x, y: event.clientY - drag.y };
    place();
  });
  for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
    grip.addEventListener(type, event => {
      if (drag?.id === event.pointerId) endDrag();
    });
  }
  grip.addEventListener('keydown', event => {
    const step = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, -1], ArrowDown: [0, 1] }[event.key];
    if (!step && event.key !== 'Home') return;
    event.preventDefault();
    event.stopPropagation();
    if (!step) return dock();
    const bounds = panel.getBoundingClientRect();
    position = { x: bounds.left + step[0] * 16, y: bounds.top + step[1] * 16 };
    place();
  });
  grip.addEventListener('dblclick', dock);
  home.addEventListener('click', dock);
  document.getElementById('camera-hide').addEventListener('click', () => {
    document.getElementById('camera-window-visible').click();
  });
  // Move the same canvas between the inspector, floating view and dialog.
  const grid = document.getElementById('camera-grid');
  const dialog = document.getElementById('camera-dialog');
  const toggle = document.getElementById('camera-window-visible');
  function restorePreview() {
    endDrag();
    panel.hidden = !toggle.checked;
    document.getElementById(toggle.checked ? 'camera-dock' : 'camera-inline').append(grid);
    place();
  }
  function expand() {
    endDrag();
    panel.hidden = true;
    dialog.append(grid);
    dialog.showModal();
  }
  toggle.addEventListener('change', restorePreview);
  document.getElementById('camera-expand').addEventListener('click', expand);
  document.getElementById('camera-popout').addEventListener('click', expand);
  dialog.addEventListener('close', restorePreview);
  restorePreview();
  window.addEventListener('blur', endDrag);
  window.addEventListener('resize', place);
  const observer = new ResizeObserver(place);
  observer.observe(panel);
  observer.observe(header);
})();
