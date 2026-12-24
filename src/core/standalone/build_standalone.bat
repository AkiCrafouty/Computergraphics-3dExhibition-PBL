@echo off
rem Xu's geometry + clipping module, standalone build (no dependency on other members)
rem Usage: build.bat
setlocal

set VCVARS="D:\Visual Studio\Microsoft Visual Studio2026\Community\VC\Auxiliary\Build\vcvars64.bat"
if not exist %VCVARS% (
    echo [ERROR] vcvars64.bat not found. Edit VCVARS to your Visual Studio path.
    exit /b 1
)
call %VCVARS% >nul

cl /nologo /utf-8 /EHsc /std:c++17 /W3 /O2 geom.cpp demo_exp1.cpp /Fe:demo.exe
if errorlevel 1 (
    echo [ERROR] build failed
    exit /b 1
)

echo.
echo [OK] demo.exe generated. Run it to print the experiment-1 clipping log.
endlocal
