@echo off
setlocal EnableExtensions DisableDelayedExpansion
if not "%~2"=="" goto usage
if "%~1"=="" goto msvc
if /i "%~1"=="mingw" goto mingw

:usage
echo Usage: build.bat [mingw] 1>&2
exit /b 2

:msvc
set "build=build-msvc"
set "jobs=1"
set "bin=build-msvc\Release"
goto prepare

:mingw
set "build=build-mingw"
set "jobs=6"
set "bin=build-mingw"

:prepare
pushd "%~dp0" || exit /b 1
rem CMake registers the demo tests only if their data directories exist.
for %%D in (Original_Frunze Garage_Demo_MEGA_2005-06-02) do (
    if not exist "Data\%%D\settings.bin" (
        echo Missing Data\%%D\settings.bin 1>&2
        goto missing
    )
    cmake "-DROOT=%CD%/Data/%%D" "-DDEMO=%%D" -P tests/archive.cmake
    if errorlevel 1 goto failed
)

if /i "%~1"=="mingw" (
    cmake -S . -B "%build%" -G Ninja -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON "-DLRC1_DATA:PATH=%CD%/Data"
) else (
    cmake -S . -B "%build%" -G "Visual Studio 17 2022" -A x64 -DBUILD_TESTING=ON "-DLRC1_DATA:PATH=%CD%/Data"
)
if errorlevel 1 goto failed
cmake --build "%build%" --config Release -j %jobs%
if errorlevel 1 goto failed
ctest --test-dir "%build%" -C Release --output-on-failure --no-tests=error -j 3
if errorlevel 1 goto failed
cmake --install "%build%" --config Release --prefix "%CD%"
if errorlevel 1 goto failed
for %%F in (LRC1_Frunze.exe LRC1_MEGA.exe) do (
    cmake -E copy_if_different "%bin%\%%F" "%%F"
    if errorlevel 1 goto failed
    cmake -E compare_files "%bin%\%%F" "%%F"
    if errorlevel 1 (
        echo Installed file mismatch: %%F 1>&2
        goto failed
    )
)
echo Both demo executables are ready in the SDK directory.
popd
exit /b 0

:missing
popd
exit /b 2

:failed
set "result=%errorlevel%"
popd
exit /b %result%
