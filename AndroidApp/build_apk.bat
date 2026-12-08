@echo off
setlocal
cd /d "%~dp0"

set "GRADLE_EXE=gradle"
if defined GRADLE_HOME if exist "%GRADLE_HOME%\bin\gradle.bat" set "GRADLE_EXE=%GRADLE_HOME%\bin\gradle.bat"

if "%GRADLE_EXE%"=="gradle" (
    where gradle >nul 2>nul
    if errorlevel 1 (
        echo [ERROR] Gradle 8.9 was not found. Install Gradle 8.9 and add its bin folder to PATH,
        echo         or set GRADLE_HOME to the Gradle installation directory.
        exit /b 1
    )
)

call "%GRADLE_EXE%" --version
if errorlevel 1 exit /b 1
call "%GRADLE_EXE%" --no-daemon :app:assembleDebug
if errorlevel 1 exit /b 1

echo.
echo APK created:
echo %~dp0app\build\outputs\apk\debug\app-debug.apk
endlocal
