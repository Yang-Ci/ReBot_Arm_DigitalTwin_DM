const CACHE_NAME = 'rebot-arm-pwa-dm-20261231-5-wrist1';
const APP_SHELL = [
  "/",
  "/index.html",
  "/manifest.webmanifest",
  "/favicon.png",
  "/models/dm-poses.png?v=20261231-dm5",
  "/js/appearance.js?v=20261231-dm1",
  "/css/rebot-sim.css?v=20261231-wrist1",
  "/js/pwa.js?v=20261231-dm1",
  "/js/i18n.js?v=20261231-wrist1",
  "/js/ros/rebot-ros-client.js?v=20261231-dm3",
  "/js/camera-window.js?v=20261231-dm1",
  "/js/control-mode.js?v=20261231-dm1",
  "/js/ros/dm-motion.js?v=20261231-dm1",
  "/js/ros/rebot-ros-ui.js?v=20261231-wrist1",
  "/lib/three-r128.min.js",
  "/lib/STLLoader-umd.js",
  "/lib/ColladaLoader.js",
  "/lib/URDFLoader.js",
  "/js/wrist-camera.js?v=20261231-wrist",
  "/js/tcp-kinematics.js?v=20261231-dm1",
  "/js/tcp-gizmo.js?v=20261231-dm1",
  "/js/joint-callouts.js?v=20261231-dm1",
  "/js/pose-library.js?v=20261231-dm1",
  "/js/rebot-sim.js?v=20261231-wrist1",
  "/js/rebot-llm.js?v=20261231-dm1",
  "/js/boot.js?v=20261231-dm1"
];

self.addEventListener('install', (event) => {
  event.waitUntil(
    caches.open(CACHE_NAME)
      .then((cache) => cache.addAll(APP_SHELL))
      .then(() => self.skipWaiting())
  );
});

self.addEventListener('activate', (event) => {
  event.waitUntil(
    caches.keys()
      .then((keys) => Promise.all(
        keys.filter((key) => key.startsWith('rebot-arm-pwa-') && key !== CACHE_NAME).map((key) => caches.delete(key))
      ))
      .then(() => self.clients.claim())
  );
});

self.addEventListener('fetch', (event) => {
  const request = event.request;
  const url = new URL(request.url);

  if (request.method !== 'GET' || url.origin !== self.location.origin) return;

  if (
    url.pathname.startsWith('/api/')
    || request.mode === 'navigate'
    || url.pathname.endsWith('.html')
    || url.pathname.endsWith('.js')
    || url.pathname.endsWith('.css')
  ) {
    event.respondWith(fetch(request));
    return;
  }

  event.respondWith(
    caches.match(request).then((cached) => {
      if (cached) return cached;
      return fetch(request).then((response) => {
        if (!response || response.status !== 200) return response;
        const copy = response.clone();
        caches.open(CACHE_NAME).then((cache) => cache.put(request, copy));
        return response;
      });
    })
  );
});
