@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"

echo [1/2] Compilando recurso binario del DEM Copernicus (resources.rc)...
windres resources.rc -O coff -o resources.res
if %ERRORLEVEL% NEQ 0 (
    echo [ERROR] Fallo windres. Verifica que MinGW/CodeBlocks este en el PATH.
    pause
    exit /b 1
)

echo [2/2] Compilando TiticacaMesh.exe (C++17 puro + WinAPI + GDI+ + OpenGL32 + WinHTTP)...
g++ -std=c++17 -O2 -Wall -Wextra -municode -mwindows ^
    src\main.cpp resources.res -o TiticacaMesh.exe ^
    -static-libgcc -static-libstdc++ -Wl,-Bstatic -lwinpthread -Wl,-Bdynamic ^
    -lgdiplus -lopengl32 -lglu32 -lwinhttp -lcomdlg32 -lshell32 -lole32 -lgdi32 -luser32
if %ERRORLEVEL% NEQ 0 (
    echo [ERROR] Fallo la compilacion de C++.
    pause
    exit /b 1
)

echo.
echo ====================================================================
echo   COMPILACION EXITOSA: TiticacaMesh.exe generado correctamente
echo ====================================================================
endlocal
