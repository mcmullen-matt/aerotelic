@echo off
rem Author a wing from an English description with Claude: ue\tools\wing_author.py,
rem run with the diagnostic venv's python (the Anthropic SDK lives there).
rem
rem   wing_author.bat "<description>" [--out <wing.yaml>] [--into <project.yaml>] [--model ...]
rem   wing_author.bat --interactive
rem   wing_author.bat tools            (exercise the tools; no model, no key)
rem
rem Needs core\build\Release\wing_author_cli.exe (cmake --build core\build --config Release --target wing_author_cli)
rem and, for --panel checks, the editor build (ue\build_editor.bat).
setlocal
set VENV=%~dp0..\..\..\aerotelic_opt\diag_venv
if not exist "%VENV%\Scripts\python.exe" (
  echo The diagnostic venv is missing: %VENV%
  echo Create it with:  "C:\Users\Matt\micromamba\envs\WingDesigner\python.exe" -m venv --system-site-packages "%VENV%"
  echo then:            "%VENV%\Scripts\python.exe" -m pip install anthropic
  exit /b 1
)
"%VENV%\Scripts\python.exe" -u "%~dp0wing_author.py" %*
