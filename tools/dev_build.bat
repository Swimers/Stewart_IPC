@echo off
REM Developer helper: sources VS 2017 environment and runs cmake --build.
REM Adjust the vcvars path below if VS is installed elsewhere.
call "D:\Program Files (x86)\Microsoft Visual Studio\2017\Community\VC\Auxiliary\Build\vcvars64.bat" >nul
cmake --build build --config Debug
