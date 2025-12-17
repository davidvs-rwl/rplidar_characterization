const CACHE_NAME = 'rplidar-dashboard-v1';
self.addEventListener('install', (e) => e.waitUntil(caches.open(CACHE_NAME).then(c => c.addAll(['/','index.html','manifest.json'])).then(() => self.skipWaiting())));
self.addEventListener('activate', (e) => e.waitUntil(self.clients.claim()));
self.addEventListener('fetch', (e) => { if (e.request.url.startsWith('ws')) return; e.respondWith(caches.match(e.request).then(r => r || fetch(e.request))); });
