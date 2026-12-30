@echo off
setlocal EnableExtensions DisableDelayedExpansion
pushd "%~dp0.." || exit /b 1
set "report=User\QA-%RANDOM%-%RANDOM%"
if exist "%report%" goto failed
for %%M in (Frunze MEGA) do (
    if not exist "LRC1_%%M.exe" goto failed
    if not exist "docs\frames\%%M-2005.png" goto failed
    if not exist "docs\frames\%%M-SDK.png" goto failed
    echo Checking %%M
    "LRC1_%%M.exe" --render-test "%report%\%%M"
    if errorlevel 1 goto failed
    type "%report%\%%M\render.log"
)
echo Frames, AVI and logs under "%CD%\%report%"
popd
exit /b 0

:failed
echo Render test failed. Check "%report%" and the SDK installation. 1>&2
popd
exit /b 1
