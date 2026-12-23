@echo off
setlocal
cd /d "%~dp0"
set "PY_EXE="

if exist "%USERPROFILE%\anaconda3\python.exe" set "PY_EXE=%USERPROFILE%\anaconda3\python.exe"
if not defined PY_EXE if exist "%USERPROFILE%\miniconda3\python.exe" set "PY_EXE=%USERPROFILE%\miniconda3\python.exe"
if not defined PY_EXE (
    for /f "delims=" %%i in ('where python 2^>nul') do (
        echo %%i | find /i "WindowsApps" >nul
        if errorlevel 1 if not defined PY_EXE set "PY_EXE=%%i"
    )
)

if not defined PY_EXE (
    echo [ERROR] Python 3 not found. Please install Anaconda or Python 3.
    pause
    exit /b 1
)

echo Python: %PY_EXE%
echo Starting Auto-Align Wireless Charger Console...
"%PY_EXE%" -u server.py %*
pause
