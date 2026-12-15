@echo off
REM Cai 1 lan (Windows). Can Python 3.10+ (tai o python.org, nho tich "Add python.exe to PATH").
cd /d "%~dp0"
set PYTHONUTF8=1
py -3 -m venv venv || python -m venv venv
venv\Scripts\python -m pip install -U pip
venv\Scripts\pip install -r requirements.txt
echo.
echo Xong. Chay: run.bat   (hoac run.bat --no-llm neu chua cai Ollama)
pause
