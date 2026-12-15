// Runs the unchanged Python backend (rmc + rmcsim) inside the browser with Pyodide.
// Messages in : {id, method, path, body}      Messages out: {type:'status'|'ready'|'error'|'result', ...}
const PYODIDE = 'https://cdn.jsdelivr.net/pyodide/v0.27.7/full/';
importScripts(PYODIDE + 'pyodide.js');

let py = null;
const status = (text) => postMessage({ type: 'status', text });

async function boot() {
  status('Descargando Python (Pyodide)…');
  py = await loadPyodide({ indexURL: PYODIDE });
  status('Descargando numpy y scipy…');
  await py.loadPackage(['numpy', 'scipy']);
  status('Cargando el simulador…');
  const buf = await (await fetch(new URL('../py/rmc_src.zip', self.location))).arrayBuffer();
  py.unpackArchive(buf, 'zip', { extractDir: '/home/pyodide/app' });
  py.runPython(`
import sys
sys.path.insert(0, "/home/pyodide/app")
from rmcsim.server import Simulator, build_routes, handle_api
_routes = build_routes(Simulator())
def _handle(method, path, body):
    status, text = handle_api(_routes, method, path, body)
    return [status, text]
`);
  postMessage({ type: 'ready' });
}

const booted = boot().catch((e) => postMessage({ type: 'error', text: String((e && e.message) || e) }));

onmessage = async (ev) => {
  const { id, method, path, body } = ev.data;
  await booted;
  try {
    const res = py.globals.get('_handle')(method, path, body || '');
    const [statusCode, text] = res.toJs();
    res.destroy();
    postMessage({ type: 'result', id, status: statusCode, text });
  } catch (e) {
    postMessage({ type: 'result', id, status: 500, text: JSON.stringify({ error: String((e && e.message) || e) }) });
  }
};
