// Thin fetch wrappers around the local rmcsim server.
async function request(method, url, body) {
  const res = await fetch(url, {
    method,
    headers: body ? { 'Content-Type': 'application/json' } : undefined,
    body: body ? JSON.stringify(body) : undefined,
  });
  const data = await res.json();
  if (!res.ok) throw new Error(data.error || res.statusText);
  return data;
}
export const get = (url) => request('GET', url);
export const post = (url, body) => request('POST', url, body ?? {});
export const api = {
  model: () => get('/api/model'),
  config: () => get('/api/config'),
  setConfig: (c) => post('/api/config', c),
  fk: (q, dynamics = false) => post('/api/fk', { q, dynamics }),
  ik: (p, q_ref) => post('/api/ik', { p, q_ref }),
  ikIter: (p, q0, method, damping) => post('/api/ik_iterative', { p, q0, method, damping }),
  move: (kind, q0, target, speed, mode) => post('/api/move', { kind, q0, target, speed, mode }),
  workspace: (n) => post('/api/workspace', { n }),
  slice: (axis, value, n = 41, half = 3.0) => post('/api/slice', { axis, value, n, half }),
  program: (code, q0) => post('/api/program', { code, q0 }),
  challenges: () => get('/api/challenges'),
  check: (id, state) => post('/api/challenge/check', { id, state }),
  examples: () => get('/api/examples'),
};
