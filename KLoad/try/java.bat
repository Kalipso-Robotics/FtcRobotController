@echo off
rem Sets J to the bin folder of a Java 11 or newer that can compile. Android Studio brings one.
set "J="
call :test "%JAVA_HOME%\bin"
call :test "%ProgramFiles%\Android\Android Studio\jbr\bin"
call :test "%LOCALAPPDATA%\Programs\Android Studio\jbr\bin"
if defined J exit /b 0
echo No Java that can compile was found. Install Android Studio, then open this again.
pause
exit /b 1
:test
if defined J exit /b
if not exist "%~1\javac.exe" exit /b
"%~1\javac.exe" --release 11 -version >nul 2>&1 && set "J=%~1"
exit /b
