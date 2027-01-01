// Newest copy when online, saved copy when offline.
const CACHE = 'kettlebell';
const FILES = ['./', 'manifest.json', 'icon-180.png', 'icon-192.png', 'body/body.js', 'body/body.bin', 'body/muscles.png'];
self.addEventListener('install', e => e.waitUntil(caches.open(CACHE).then(c => c.addAll(FILES)).then(() => self.skipWaiting())));
self.addEventListener('activate', e => e.waitUntil(self.clients.claim()));
self.addEventListener('fetch', e => {
  const u = new URL(e.request.url);
  if (e.request.method !== 'GET' || u.pathname.endsWith('version.json')) return;
  const own = u.origin === location.origin, font = /(^|\.)fonts\.(googleapis|gstatic)\.com$/.test(u.hostname);
  if (!own && !font) return;
  const save = r => { if (r.ok || r.type === 'opaque') { const k = r.clone(); caches.open(CACHE).then(c => c.put(e.request, k)); } return r; };
  if (font) return e.respondWith(caches.match(e.request).then(h => h || fetch(e.request).then(save)));
  e.respondWith(Promise.race([
    fetch(e.request, { cache: 'no-cache' }).then(save),
    new Promise((_, no) => setTimeout(no, 5000))
  ]).catch(() => caches.match(e.request, { ignoreSearch: true }).then(h => h || fetch(e.request))));
});
