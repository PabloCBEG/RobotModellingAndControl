// Minimal Python code editor: textarea + highlighted mirror + line numbers.
const KEYWORDS = new Set('and as assert break class continue def del elif else except finally for from global if import in is lambda nonlocal not or pass raise return try while with yield True False None'.split(' '));
const NAMES = new Set('arm kin dyn np math rmc print range len abs min max sum round float int list enumerate zip sorted TargetError MotionError REACHABLE UNREACHABLE LIMITS SINGULAR NO_CONVERGENCE'.split(' '));
const LINE_H = 20, PAD = 8;

const esc = (s) => s.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');

export function highlight(code) {
  const re = /(#[^\n]*)|("""[\s\S]*?"""|"(?:\\.|[^"\\\n])*"|'(?:\\.|[^'\\\n])*')|(\b\d+(?:\.\d+)?(?:e[+-]?\d+)?\b)|([A-Za-z_]\w*)(?=\s*\()|([A-Za-z_]\w*)|([\s\S])/g;
  let out = '', m;
  while ((m = re.exec(code))) {
    if (m[1]) out += `<span class="tk-c">${esc(m[1])}</span>`;
    else if (m[2]) out += `<span class="tk-s">${esc(m[2])}</span>`;
    else if (m[3]) out += `<span class="tk-n">${m[3]}</span>`;
    else if (m[4]) out += KEYWORDS.has(m[4]) ? `<span class="tk-k">${m[4]}</span>` : NAMES.has(m[4]) ? `<span class="tk-b">${m[4]}</span>` : `<span class="tk-f">${m[4]}</span>`;
    else if (m[5]) out += KEYWORDS.has(m[5]) ? `<span class="tk-k">${m[5]}</span>` : NAMES.has(m[5]) ? `<span class="tk-b">${m[5]}</span>` : m[5];
    else out += esc(m[6]);
  }
  return out + '\n';
}

export class CodeEditor {
  constructor(host, { onChange } = {}) {
    host.classList.add('code-editor');
    host.innerHTML = `<div class="ce-gutter"></div><div class="ce-body"><pre class="ce-hl" aria-hidden="true"><div class="ce-band active" hidden></div><div class="ce-band error" hidden></div><code></code></pre><textarea class="ce-ta" spellcheck="false" autocapitalize="off" autocomplete="off" wrap="off"></textarea></div>`;
    this.gutter = host.querySelector('.ce-gutter');
    this.pre = host.querySelector('.ce-hl');
    this.code = this.pre.querySelector('code');
    this.ta = host.querySelector('.ce-ta');
    this.bandActive = this.pre.querySelectorAll('.ce-band')[0];
    this.bandError = this.pre.querySelectorAll('.ce-band')[1];
    this.onChange = onChange;
    this.ta.addEventListener('input', () => { this.render(); this.onChange?.(); });
    this.ta.addEventListener('scroll', () => this.syncScroll());
    this.ta.addEventListener('keydown', (e) => {
      if (e.key === 'Tab') {
        e.preventDefault();
        const { selectionStart: s, selectionEnd: t } = this.ta;
        this.ta.setRangeText('    ', s, t, 'end');
        this.render();
      }
    });
    this.render();
  }
  get value() { return this.ta.value; }
  set value(v) { this.ta.value = v; this.render(); this.setActiveLine(null); this.setErrorLine(null); }
  get readOnly() { return this.ta.readOnly; }
  set readOnly(v) { this.ta.readOnly = v; }
  render() {
    this.code.innerHTML = highlight(this.ta.value);
    const n = this.ta.value.split('\n').length;
    this.gutter.innerHTML = Array.from({ length: n }, (_, i) => `<div data-l="${i + 1}">${i + 1}</div>`).join('');
    this.syncScroll();
  }
  syncScroll() {
    this.pre.scrollTop = this.ta.scrollTop; this.pre.scrollLeft = this.ta.scrollLeft;
    this.gutter.scrollTop = this.ta.scrollTop;
  }
  _band(el, line) {
    el.hidden = line == null;
    if (line != null) el.style.top = `${PAD + (line - 1) * LINE_H}px`;
  }
  setActiveLine(line) {
    this._band(this.bandActive, line);
    this.gutter.querySelectorAll('.cur').forEach((e) => e.classList.remove('cur'));
    if (line != null) {
      this.gutter.querySelector(`[data-l="${line}"]`)?.classList.add('cur');
      const top = PAD + (line - 1) * LINE_H;
      if (top < this.ta.scrollTop || top > this.ta.scrollTop + this.ta.clientHeight - 2 * LINE_H) this.ta.scrollTop = Math.max(0, top - 3 * LINE_H);
    }
  }
  setErrorLine(line) { this._band(this.bandError, line); }
}
