@echo off
setlocal
if not defined UCRT64_BIN set "UCRT64_BIN=C:\msys64\ucrt64\bin"
if not exist "%UCRT64_BIN%\g++.exe" (
    echo Install the MSYS2 UCRT64 dependencies from README.md or set UCRT64_BIN.
    exit /b 1
)
set "PATH=%UCRT64_BIN%;%PATH%"
pushd "%~dp0" || exit /b 1
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
if not errorlevel 1 cmake --build build --parallel
set "BUILD_RESULT=%ERRORLEVEL%"
popd
exit /b %BUILD_RESULT%
