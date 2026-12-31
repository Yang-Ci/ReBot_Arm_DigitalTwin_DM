// Set the initial palette before the first paint, including in the installed app.
(() => {
  const key = 'rebot-dm-appearance';
  const root = document.documentElement;
  const system = window.matchMedia('(prefers-color-scheme: dark)');
  let preferred;
  try {
    const saved = localStorage.getItem(key);
    if (saved === 'light' || saved === 'dark') preferred = saved;
  } catch { /* Storage is optional in a private web view. */ }

  function apply() {
    const theme = preferred || (system.matches ? 'dark' : 'light');
    root.dataset.theme = theme;
    const button = document.getElementById('appearance-toggle');
    if (!button) return;
    const label = theme === 'dark' ? 'panel.lightMode' : 'panel.darkMode';
    button.dataset.i18nTitle = button.dataset.i18nAria = label;
    button.title = window.rebotI18n.t(label);
    button.setAttribute('aria-label', button.title);
    document.querySelector('meta[name="theme-color"]').content =
      getComputedStyle(root).getPropertyValue('--bg').trim();
  }

  apply();
  document.addEventListener('DOMContentLoaded', () => {
    apply();
    system.addEventListener('change', () => { if (!preferred) apply(); });
    document.getElementById('appearance-toggle').addEventListener('click', () => {
      preferred = root.dataset.theme === 'dark' ? 'light' : 'dark';
      apply();
      try { localStorage.setItem(key, preferred); } catch { /* Keep it for this page. */ }
    });
  }, { once: true });
})();
