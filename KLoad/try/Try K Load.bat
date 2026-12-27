@echo off
rem Double-click me. Starts K Load's test page with a pretend robot and opens it in the browser.
cd /d "%~dp0"
call java.bat || exit /b 1
echo Getting K Load ready
if exist build\load rmdir /s /q build\load
if exist build\ftc rmdir /s /q build\ftc
mkdir build\load build\ftc
"%J%\javac.exe" --release 8 -nowarn -Xlint:none -encoding UTF-8 -sourcepath load\ftc -d build\ftc load\ftc\com\qualcomm\robotcore\eventloop\opmode\*.java load\ftc\org\firstinspires\ftc\robotcore\external\*.java
if errorlevel 1 (pause & exit /b 1)
"%J%\javac.exe" --release 11 -nowarn -Xlint:none -encoding UTF-8 -cp build\ftc -sourcepath ..\core\src\main\java;..\cli\src\main\java;load\src -d build\load load\src\com\kalipso\kload\cli\*.java
if errorlevel 1 (pause & exit /b 1)
"%J%\java.exe" -cp build\load;build\ftc com.kalipso.kload.cli.LoadLab load\web "%USERPROFILE%\.kload\test-page" 8004 %*
