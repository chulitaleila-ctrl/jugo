@echo off
cd /d "%~dp0"
cmake -B build -A x64 || goto :fin
cmake --build build --config Release --parallel || goto :fin
echo.
echo Listo: build\Jugo_artefacts\Release\VST3\Jugo.vst3
:fin
pause
