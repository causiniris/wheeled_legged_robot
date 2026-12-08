@echo off
setlocal
set "SIM_PYTHON=%~dp0.venv\Scripts\python.exe"
if not exist "%SIM_PYTHON%" (
  echo Simulation Python environment missing. See "%~dp0README.md".
  pause
  exit /b 1
)
cd /d "%~dp0..\.." || exit /b 1
"%SIM_PYTHON%" -B -m simulation.wheel_legged.jump %*
set "SIM_EXIT=%ERRORLEVEL%"
if not "%SIM_EXIT%"=="0" pause
exit /b %SIM_EXIT%
