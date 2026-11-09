'use strict';
const CACHE='autolabor-voice-v1';
const SHELL=['/','/app.js','/app.css','/manifest.webmanifest','/icon-192.png','/icon-512.png'];
self.addEventListener('install',e=>e.waitUntil(caches.open(CACHE).then(c=>c.addAll(SHELL)).then(()=>self.skipWaiting())));
self.addEventListener('activate',e=>e.waitUntil(caches.keys().then(keys=>Promise.all(keys.filter(k=>k!==CACHE).map(k=>caches.delete(k)))).then(()=>self.clients.claim())));
// Never cache API responses, upload audio or replay commands after reconnection.
self.addEventListener('fetch',e=>{
  const url=new URL(e.request.url);
  if(e.request.method!=='GET'||url.origin!==self.location.origin||!SHELL.includes(url.pathname))return;
  e.respondWith(fetch(e.request).catch(()=>caches.match(url.pathname)));
});
