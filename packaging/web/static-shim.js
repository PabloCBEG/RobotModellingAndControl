// Static (serverless) build: the page keeps calling fetch('/api/...'); here those calls are answered
// by the Python backend running in a Web Worker (Pyodide). Everything runs in the visitor's browser.
(() => {
  const worker = new Worker(new URL('./pyworker.js', document.currentScript.src));
  const pending = new Map();
  let nextId = 1;
  let resolveReady, rejectReady;
  const ready = new Promise((res, rej) => { resolveReady = res; rejectReady = rej; });
  ready.catch(() => {});

  const banner = document.createElement('div');
  banner.style.cssText = 'position:fixed;left:50%;top:12px;transform:translateX(-50%);z-index:99999;background:#1f2937;color:#fff;font:14px system-ui;padding:10px 16px;border-radius:8px;box-shadow:0 4px 16px rgba(0,0,0,.3);max-width:90vw';
  banner.textContent = 'Preparando el simulador (Python en tu navegador)…';
  const attach = () => document.body.appendChild(banner);
  if (document.body) attach(); else addEventListener('DOMContentLoaded', attach);

  worker.onmessage = (ev) => {
    const m = ev.data;
    if (m.type === 'status') banner.textContent = m.text + ' (solo la primera vez; luego queda en caché)';
    else if (m.type === 'ready') { resolveReady(); banner.remove(); }
    else if (m.type === 'error') { banner.style.background = '#991b1b'; banner.textContent = 'No se pudo cargar Python: ' + m.text; rejectReady(new Error(m.text)); }
    else if (m.type === 'result') { const p = pending.get(m.id); pending.delete(m.id); p && p(m); }
  };

  const realFetch = window.fetch.bind(window);
  window.fetch = async (input, init) => {
    const url = new URL(typeof input === 'string' ? input : input.url, location.href);
    if (url.origin !== location.origin || !url.pathname.startsWith('/api/')) return realFetch(input, init);
    await ready;
    const method = ((init && init.method) || 'GET').toUpperCase();
    const body = init && init.body ? String(init.body) : '';
    const id = nextId++;
    const m = await new Promise((res) => { pending.set(id, res); worker.postMessage({ id, method, path: url.pathname, body }); });
    return new Response(m.text, { status: m.status, headers: { 'Content-Type': 'application/json' } });
  };
})();
