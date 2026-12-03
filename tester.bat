@echo off
rem Lance les tests automatiques du simulateur.
cd /d "%~dp0"
cargo test
pause
