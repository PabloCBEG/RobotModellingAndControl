#!/bin/bash
cd "$(dirname "$0")"
if command -v python3 >/dev/null; then python3 iniciar_simulador.py "$@"; else
  echo "No se encuentra Python 3. Instálalo desde https://www.python.org/downloads/"; fi
read -n 1 -s -r -p "Pulsa una tecla para cerrar..."
