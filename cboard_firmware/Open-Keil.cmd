@echo off
setlocal
set "KEIL_EXE=D:\KEIL\UV4\UV4.exe"
if not exist "%KEIL_EXE%" set "KEIL_EXE=D:\Keil5\UV4\UV4.exe"
for %%I in ("%~dp0.") do set "KEIL_PROJECT_DIR=%%~fI"

if not exist "%KEIL_EXE%" (
    echo Keil executable not found: %KEIL_EXE%
    pause
    exit /b 1
)

rem Use a drive letter so the source browser sees an ASCII project path.
set "KEIL_DRIVE="
for %%D in (Y X W V) do (
    if not defined KEIL_DRIVE if not exist "%%D:\" (
        subst %%D: "%KEIL_PROJECT_DIR%"
        if not errorlevel 1 set "KEIL_DRIVE=%%D:"
    )
)
if not defined KEIL_DRIVE (
    echo Could not map the project to Y:, X:, W: or V:.
    pause
    exit /b 1
)

pushd "%KEIL_DRIVE%\."
start "" /wait "%KEIL_EXE%" "%KEIL_DRIVE%\basic_framework.uvprojx"
set "KEIL_EXIT=%ERRORLEVEL%"
popd
subst %KEIL_DRIVE% /D
exit /b %KEIL_EXIT%
