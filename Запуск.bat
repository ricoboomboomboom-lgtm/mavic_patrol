@echo off
chcp 65001 >nul
cd /d "%~dp0"
set "WEBOTS="
if exist "%~dp0webots.path" set /p WEBOTS=<"%~dp0webots.path"
if not exist "%WEBOTS%" set "WEBOTS=%ProgramFiles%\Webots\msys64\mingw64\bin\webotsw.exe"
if not exist "%WEBOTS%" set "WEBOTS=%ProgramFiles(x86)%\Webots\msys64\mingw64\bin\webotsw.exe"
if not exist "%WEBOTS%" if defined WEBOTS_HOME set "WEBOTS=%WEBOTS_HOME%\msys64\mingw64\bin\webotsw.exe"
if not exist "%WEBOTS%" (
  echo Webots не найден. Установите Webots R2025a.
  echo Ожидался файл:
  echo "%WEBOTS%"
  pause
  exit /b 1
)
if not exist "%~dp0controllers\mavic_manual\mavic_manual.exe" (
  echo Не найден контроллер пульта controllers\mavic_manual\mavic_manual.exe
  pause
  exit /b 1
)
if not exist "%~dp0controllers\mavic2pro_controller\mavic2pro_controller.exe" (
  echo Не найден контроллер патруля controllers\mavic2pro_controller\mavic2pro_controller.exe
  pause
  exit /b 1
)
if not exist "%~dp0panel\Панель.exe" (
  echo Не найдена программа панели panel\Панель.exe
  pause
  exit /b 1
)
start "" "%~dp0panel\Панель.exe"
exit /b 0
