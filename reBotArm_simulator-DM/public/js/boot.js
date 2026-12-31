(function () {
  const panel = document.querySelector('.control-panel');
  // Connection diagnostics and camera previews can work without WebGL.
  // Motion, teaching and controller changes wait for model initialization.
  const waiting = document.querySelectorAll([
    '.section:not(.ros-section, .camera-section, .log-section, .safety-section)',
    '.ros-section .switch-row', '.ros-section .button-grid:not(:has(#ros-connect))',
    '.camera-section .button-grid', '[data-model-control]'
  ].join(','));
  for (const control of waiting) control.inert = true;
  panel.inert = false;
  window.addEventListener('rebot-model-ready', () => {
    for (const control of waiting) control.inert = false;
  }, { once: true });

  function showLoadError(key) {
    const status = document.getElementById('load-status');
    const message = document.getElementById('loading-text');
    if (status.classList.contains('ready')) return;
    status.classList.add('failed');
    status.lastElementChild.dataset.i18n = 'app.failed';
    status.lastElementChild.textContent = window.rebotI18n.t('app.failed');
    message.dataset.i18n = key;
    message.textContent = window.rebotI18n.t(key);
  }
  window.addEventListener('rebot-model-error', event => showLoadError(event.detail));

  function loadConsole() {
    // Request geometry in parallel with Three.js. Older servers only have STL.
    window.reBotVisuals = fetch('./api/visuals-v1')
      .then(response => response.ok ? response.arrayBuffer() : null)
      .catch(() => null);
    const scripts = document.getElementById('console-scripts').content.querySelectorAll('script');
    for (const source of scripts) {
      const script = document.createElement('script');
      script.async = false; // parallel downloads with ordered execution
      script.src = source.getAttribute('src');
      script.onerror = () => showLoadError('load.error');
      document.body.appendChild(script);
    }
  }

  loadConsole();
})();
