@echo off
setlocal
py -3 -c "import sys; sys.exit(0 if sys.version_info >= (3,10) else 1)" >nul 2>nul
if errorlevel 1 goto bundled_python
if "%~1"=="" (py -3 "%~dp0person_approach\run_person_approach.py" demo) else (py -3 "%~dp0person_approach\run_person_approach.py" %*)
exit /b %errorlevel%
:bundled_python
set "MIRS_PERSON_PY=%USERPROFILE%\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe"
if not exist "%MIRS_PERSON_PY%" goto use_python
if "%~1"=="" ("%MIRS_PERSON_PY%" "%~dp0person_approach\run_person_approach.py" demo) else ("%MIRS_PERSON_PY%" "%~dp0person_approach\run_person_approach.py" %*)
exit /b %errorlevel%
:use_python
if "%~1"=="" (python "%~dp0person_approach\run_person_approach.py" demo) else (python "%~dp0person_approach\run_person_approach.py" %*)
exit /b %errorlevel%
