"""Arranca el simulador 3D con un solo comando (usado por los lanzadores de doble clic).

Crea un entorno virtual ``.venv`` la primera vez, instala el paquete (NumPy y SciPy) y abre
el simulador en el navegador. Solo usa la biblioteca estándar. Argumentos extra se pasan a
``rmc-sim`` (p. ej. ``--port 9000 --no-browser``).
"""

from __future__ import annotations

import hashlib
import subprocess
import sys
import venv
from pathlib import Path

ROOT = Path(__file__).resolve().parent
VENV = ROOT / ".venv"


def venv_python() -> Path:
    return VENV / ("Scripts/python.exe" if sys.platform == "win32" else "bin/python")


def main() -> int:
    if sys.version_info < (3, 10):
        print("Se necesita Python 3.10 o superior (https://www.python.org/downloads/).")
        return 1
    if not venv_python().exists():
        print("Primera vez: creando el entorno (puede tardar un par de minutos)...")
        venv.create(VENV, with_pip=True)
    stamp = VENV / ".rmcsim-instalado"
    digest = hashlib.sha256((ROOT / "pyproject.toml").read_bytes()).hexdigest()
    if not stamp.exists() or stamp.read_text() != digest:
        print("Instalando dependencias...")
        cmd = [str(venv_python()), "-m", "pip", "install", "-q", "-e", str(ROOT)]
        if subprocess.call(cmd) != 0:
            print("No se pudo instalar (¿hay conexión a Internet la primera vez?).")
            return 1
        stamp.write_text(digest)
    print("Abriendo el simulador. Cierra esta ventana o pulsa Ctrl+C para salir.")
    return subprocess.call([str(venv_python()), "-m", "rmcsim", *sys.argv[1:]])


if __name__ == "__main__":
    sys.exit(main())
