@echo off
chcp 65001 >nul
cd /d "%~dp0"
python -B -c "import json,urllib.request,webbrowser; u='http://127.0.0.1:8765'; s=json.load(urllib.request.urlopen(u+'/api/state',timeout=1)); assert 'yawSteps' in s and 'tiltPulse' in s; webbrowser.open(u)" 2>nul
if not errorlevel 1 exit /b 0
python -B serve_console.py
if errorlevel 1 pause
