@echo off
rem Lance le simulateur Pilomo.
rem   lancer.bat                      -> rouvre le dernier programme utilise
rem   lancer.bat C:\chemin\prog.ino   -> ouvre directement ce programme
cd /d "%~dp0"
if "%~1"=="" (cargo run --release) else (cargo run --release -- "%~1")
if errorlevel 1 pause
