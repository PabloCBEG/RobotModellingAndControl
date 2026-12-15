"""Build the static, serverless version of the simulator into ``dist/`` (deployable on Vercel).

The front end is unchanged; ``/api/*`` calls are answered in the browser by the same Python
code (``rmc`` + ``rmcsim``) running on Pyodide (see ``packaging/web/``).

    python scripts/build_web.py [output_dir]
"""

from __future__ import annotations

import re
import shutil
import sys
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "src"
WEB = SRC / "rmcsim" / "web"
PKG = ROOT / "packaging" / "web"
SHIM = '<script src="/js/static-shim.js"></script>\n'


def build(out: Path) -> None:
    if out.exists():
        shutil.rmtree(out)
    shutil.copytree(WEB, out)
    for name in ("static-shim.js", "pyworker.js"):
        shutil.copy(PKG / name, out / "js" / name)
    (out / "py").mkdir()
    with zipfile.ZipFile(out / "py" / "rmc_src.zip", "w", zipfile.ZIP_DEFLATED) as z:
        for pkg in ("rmc", "rmcsim"):
            for f in sorted((SRC / pkg).rglob("*")):
                rel = f.relative_to(SRC)
                if f.is_dir() or "__pycache__" in rel.parts or "web" in rel.parts[1:2]:
                    continue
                z.write(f, rel.as_posix())
    for html in out.glob("*.html"):
        text = html.read_text(encoding="utf-8")
        text, n = re.subn(r"(<script)", SHIM + r"\1", text, count=1)
        if n != 1:
            raise SystemExit(f"{html.name}: no <script> tag to put the shim before")
        html.write_text(text, encoding="utf-8")
    print(
        f"static build -> {out}  ({sum(f.stat().st_size for f in out.rglob('*') if f.is_file()) / 1e6:.1f} MB)"
    )


if __name__ == "__main__":
    build(Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "dist")
