@echo off
rem Root build: MinGW-w64 g++ + Win32 GDI. No third-party deps.
rem Usage: build.bat   ->  build\MiniGallery.exe
rem Four modules, one per member: GeometryClip, RasterTexture, LightingShadowRT, SceneNavApp.
setlocal
if not exist build mkdir build
g++ -O2 -std=c++17 -Wall -Wextra -finput-charset=UTF-8 -fexec-charset=UTF-8 ^
  -I src\core ^
  -o build\MiniGallery.exe ^
  src\core\GeometryClip.cpp src\core\RasterTexture.cpp src\core\LightingShadowRT.cpp src\core\SceneNavApp.cpp ^
  -lgdi32 -luser32 -static-libgcc -static-libstdc++
if errorlevel 1 (
  echo [build] FAILED
  exit /b 1
)
echo [build] OK: build\MiniGallery.exe
endlocal
