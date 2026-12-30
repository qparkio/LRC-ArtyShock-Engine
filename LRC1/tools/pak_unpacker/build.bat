@echo off
g++ -static -std=c++17 -O2 -Wall -Wextra "%~dp0pak_unpacker.cpp" "%~dp0inflate.cpp" -o "%~dp0pak_unpacker.exe"
if errorlevel 1 exit /b 1
echo Built pak_unpacker.exe successfully.
