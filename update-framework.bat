@echo off
echo Remove framework folder...
rmdir framework /s /q
..\git\bin\git.exe clone https://github.com/MikronMIK32/framework-mik32v2-sdk.git ^
--recurse-submodules framework
pause