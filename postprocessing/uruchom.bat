@echo off
chcp 65001 >nul
rem Przeciagnij plik skanu (.csv / .ply) na ten plik albo kliknij dwa razy i wybierz skan.

set PY=python
where py >nul 2>nul && set PY=py -3

%PY% -c "import numpy, scipy, matplotlib" 2>nul || (
    echo Instaluje numpy, scipy, matplotlib ...
    %PY% -m pip install numpy scipy matplotlib
)
%PY% -c "import open3d" 2>nul || (
    echo Instaluje open3d - lepsze okno 3D i siatka mebli. Jak sie nie uda, skrypt i tak zadziala.
    %PY% -m pip install open3d
)

if "%~1"=="" (
    %PY% "%~dp0pokoj.py" --pokaz --siatka
) else (
    %PY% "%~dp0pokoj.py" "%~1" --pokaz --siatka
)
pause
