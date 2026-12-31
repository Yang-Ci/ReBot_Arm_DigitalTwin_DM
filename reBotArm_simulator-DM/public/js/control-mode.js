(function () {
  function bindTabs(group, select) {
    group.forEach((tab, index) => {
      tab.addEventListener('click', () => select(tab));
      tab.addEventListener('keydown', (event) => {
        let nextIndex = null;
        if (event.key === 'ArrowRight') nextIndex = (index + 1) % group.length;
        if (event.key === 'ArrowLeft') nextIndex = (index - 1 + group.length) % group.length;
        if (event.key === 'Home') nextIndex = 0;
        if (event.key === 'End') nextIndex = group.length - 1;
        if (nextIndex === null) return;
        event.preventDefault();
        group[nextIndex].focus();
        select(group[nextIndex]);
      });
    });
  }

  const sidebar = document.getElementById('control-panel');
  const toggle = document.getElementById('sidebar-collapse');
  // Expanding a section alone shouldn't flash the scroll indicator.
  document.querySelectorAll('.scroll-area').forEach(area => {
    let idleTimer;
    area.addEventListener('scroll', () => {
      if (!idleTimer) area.classList.add('is-scrolling');
      clearTimeout(idleTimer);
      idleTimer = setTimeout(() => {
        area.classList.remove('is-scrolling');
        idleTimer = null;
      }, 650);
    }, { passive: true });
  });

  function showPanel(visible) {
    sidebar.hidden = !visible;
    toggle.setAttribute('aria-expanded', String(visible));
    toggle.dataset.i18nTitle = toggle.dataset.i18nAria = visible ? 'panel.collapse' : 'panel.expand';
    toggle.title = window.rebotI18n.t(toggle.dataset.i18nTitle);
    toggle.setAttribute('aria-label', toggle.title);
  }
  toggle.addEventListener('click', () => showPanel(sidebar.hidden));
  const tools = sidebar.querySelectorAll('.panel-tabs [role="tab"]');
  bindTabs(tools, selected => {
    tools.forEach(tab => {
      const active = tab === selected;
      tab.setAttribute('aria-selected', String(active));
      tab.tabIndex = active ? 0 : -1;
      document.getElementById(tab.getAttribute('aria-controls')).hidden = !active;
    });
  });

  const layers = document.getElementById('scene-layers');
  document.addEventListener('pointerdown', event => {
    if (!layers.contains(event.target)) layers.open = false;
  });
  layers.addEventListener('keydown', event => {
    if (event.key !== 'Escape' || !layers.open) return;
    // Let an open camera picker consume the first Escape.
    if (CSS.supports('selector(select:open)') && layers.querySelector('select:open')) return;
    layers.open = false;
    layers.querySelector('summary').focus();
  });
  layers.addEventListener('focusout', event => {
    if (event.relatedTarget && !layers.contains(event.relatedTarget)) layers.open = false;
  });

})();
