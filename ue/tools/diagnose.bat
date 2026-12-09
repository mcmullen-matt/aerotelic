@echo off
rem Diagnose an optimisation run with Claude: ue\tools\diagnose.py, run with
rem the diagnostic venv's python (the Anthropic SDK lives there, over the
rem WingDesigner environment, so that installing it never touches the
rem environment a running optimisation uses).
rem
rem   diagnose.bat <run folder> [--question "..."] [--model ...] [--dry-run]
rem   diagnose.bat verdict <episode> correct|partial|wrong [--note "..."]
rem   diagnose.bat outcome <episode> --next <run folder> [--remedy "..."]
rem   diagnose.bat episodes
rem
rem The API key: ANTHROPIC_API_KEY in the environment, else the first line of
rem %LOCALAPPDATA%\MS2 Aerodynamics\WingDesigner\anthropic.key.
setlocal
set VENV=%~dp0..\..\..\aerotelic_opt\diag_venv
if not exist "%VENV%\Scripts\python.exe" (
  echo The diagnostic venv is missing: %VENV%
  echo Create it with:  "C:\Users\Matt\micromamba\envs\WingDesigner\python.exe" -m venv --system-site-packages "%VENV%"
  echo then:            "%VENV%\Scripts\python.exe" -m pip install anthropic
  exit /b 1
)
"%VENV%\Scripts\python.exe" -u "%~dp0diagnose.py" %*
