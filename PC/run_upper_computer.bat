@echo off
setlocal
cd /d "%~dp0"

rem ---------------------------------------------------------------------
rem  Launcher for the STM32F103 VVVF PC upper computer.
rem
rem  The interpreter is the existing conda environment "vvvf", referenced by
rem  its own path. "python" on PATH is NOT used: on this machine it resolves
rem  to the Microsoft Store app-execution alias (a 0-byte stub), which exits
rem  immediately and leaves no window behind.
rem
rem  Nothing is installed unless a module is actually missing, so starting
rem  the program never depends on the network.
rem ---------------------------------------------------------------------

set "PYEXE=%USERPROFILE%\.conda\envs\vvvf\python.exe"

if not exist "%PYEXE%" (
    echo [ERROR] vvvf environment not found:
    echo         %PYEXE%
    pause
    exit /b 1
)

"%PYEXE%" -c "import tkinter" >nul 2>&1
if errorlevel 1 (
    echo [ERROR] tkinter is missing from the vvvf environment.
    echo         Repair it with:  conda install -n vvvf tk
    pause
    exit /b 1
)

"%PYEXE%" -c "import serial" >nul 2>&1
if errorlevel 1 (
    echo [setup] pyserial is missing from vvvf, installing it once ...
    "%PYEXE%" -m pip install pyserial
)

"%PYEXE%" "%~dp0upper_computer.py"
if errorlevel 1 pause
exit /b 0
