@echo off
cd /d "%~dp0"
where py >nul 2>nul && (py -3 iniciar_simulador.py %* & goto fin)
where python >nul 2>nul && (python iniciar_simulador.py %* & goto fin)
echo No se encuentra Python. Instalalo desde https://www.python.org/downloads/ (marca "Add python.exe to PATH").
:fin
pause
