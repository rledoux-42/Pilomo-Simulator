@echo off
rem ===========================================================================
rem  Installation complete du simulateur Pilomo (Windows 10 / 11)
rem
rem  1. verifie Smart App Control (qui bloque les programmes compiles sur place)
rem  2. installe le compilateur C++ de Microsoft (Build Tools pour Visual Studio)
rem  3. installe Rust
rem  4. telecharge le simulateur depuis GitHub (si ce fichier est lance seul)
rem  5. compile le simulateur et cree un raccourci sur le Bureau
rem
rem  Relancer ce fichier ne pose pas de probleme : ce qui est deja installe est saute.
rem ===========================================================================
setlocal EnableExtensions
title Installation du simulateur Pilomo
cd /d "%~dp0"

set "REPO_URL=https://github.com/rledoux-42/pilomo-simulator.git"
set "DOSSIER_DEFAUT=%USERPROFILE%\Documents\Pilomo-Simulator"
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
set "VSSETUP=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\setup.exe"
set "WINGET_OPTS=--exact --silent --accept-package-agreements --accept-source-agreements"

echo.
echo  ================================================
echo   Installation du simulateur Pilomo
echo  ================================================
echo.
echo  Duree : de 5 a 30 minutes selon ce qui est deja installe.
echo  Windows peut demander une autorisation administrateur : accepte-la.
echo.
pause

rem ---------------------------------------------------------------------------
:etape_winget
echo.
echo [1/6] Verification de winget (installateur de Windows)...
where winget >nul 2>&1
if errorlevel 1 (
    echo.
    echo  ERREUR : winget est introuvable.
    echo  Installe "Programme d'installation d'application" depuis le Microsoft Store,
    echo  puis relance ce fichier.
    start "" "ms-windows-store://pdp/?productid=9NBLGGH4NNS1"
    goto fin_erreur
)
echo  OK

rem ---------------------------------------------------------------------------
:etape_sac
echo.
echo [2/6] Verification de Smart App Control...
set "SAC="
for /f "tokens=3" %%v in ('reg query "HKLM\SYSTEM\CurrentControlSet\Control\CI\Policy" /v VerifiedAndReputablePolicyState 2^>nul ^| find "VerifiedAndReputablePolicyState"') do set "SAC=%%v"
if /i "%SAC%"=="0x1" goto sac_actif
if /i "%SAC%"=="0x2" (
    echo  Smart App Control est en mode "evaluation" : il ne bloque rien pour l'instant.
    goto etape_msvc
)
echo  OK : Smart App Control est desactive.
goto etape_msvc

:sac_actif
echo.
echo  ATTENTION : Smart App Control est ACTIVE sur ce PC.
echo  Il bloquera la compilation du simulateur (erreur 4551) et de tes programmes .ino.
echo.
echo  Pour le desactiver : Securite Windows ^> Controle des applications et du navigateur
echo  ^> Parametres de Smart App Control ^> Desactive.
echo  Attention : sur certaines versions de Windows, il ne peut plus etre reactive ensuite
echo  sans reinstaller Windows. C'est a toi de decider.
echo.
echo  [O] ouvrir Securite Windows et attendre   [C] continuer quand meme   [Q] quitter
choice /c OCQ /n /m "Ton choix (O/C/Q) : "
if errorlevel 3 goto fin_erreur
if errorlevel 2 goto etape_msvc
start "" "windowsdefender://appbrowser"
echo.
echo  Une fois le reglage change, reviens ici.
pause
goto etape_sac

rem ---------------------------------------------------------------------------
:etape_msvc
echo.
echo [3/6] Compilateur C++ (Build Tools pour Visual Studio)...
call :trouver_msvc
if defined MSVC_OK (
    echo  OK : deja installe.
    goto etape_rust
)
rem Une installation de Visual Studio existe mais sans le C++ : on ajoute le C++
call :trouver_vs
if defined VS_PATH (
    echo  Visual Studio est installe sans le C++ : ajout des outils C++...
    echo  ^(fenetre d'installation de Microsoft, plusieurs minutes^)
    "%VSSETUP%" modify --installPath "%VS_PATH%" --add Microsoft.VisualStudio.Workload.VCTools --includeRecommended --passive --norestart --wait
) else (
    echo  Installation des Build Tools 2022 avec le C++ ^(environ 2 Go, 5 a 20 minutes^)...
    winget install --id Microsoft.VisualStudio.2022.BuildTools %WINGET_OPTS% --override "--wait --passive --norestart --add Microsoft.VisualStudio.Workload.VCTools --includeRecommended"
)
call :trouver_msvc
if not defined MSVC_OK (
    echo.
    echo  ERREUR : le compilateur C++ n'a pas pu etre installe.
    echo  Installe a la main "Build Tools pour Visual Studio 2022" en cochant
    echo  "Developpement Desktop en C++", puis relance ce fichier.
    start "" "https://visualstudio.microsoft.com/fr/visual-cpp-build-tools/"
    goto fin_erreur
)
echo  OK : compilateur C++ installe.

rem ---------------------------------------------------------------------------
:etape_rust
echo.
echo [4/6] Rust...
set "PATH=%USERPROFILE%\.cargo\bin;%PATH%"
where rustup >nul 2>&1
if not errorlevel 1 goto rust_present
echo  Installation de Rust...
winget install --id Rustlang.Rustup %WINGET_OPTS%
set "PATH=%USERPROFILE%\.cargo\bin;%PATH%"
where rustup >nul 2>&1
if errorlevel 1 (
    echo.
    echo  ERREUR : Rust n'a pas pu etre installe.
    echo  Installe-le depuis https://rustup.rs puis relance ce fichier.
    start "" "https://rustup.rs"
    goto fin_erreur
)
:rust_present
echo  Mise a jour de la version stable de Rust...
rustup toolchain install stable --profile minimal
if errorlevel 1 goto erreur_reseau
rustup default stable >nul
for /f "delims=" %%v in ('rustc --version') do echo  OK : %%v

rem ---------------------------------------------------------------------------
:etape_sources
echo.
echo [5/6] Fichiers du simulateur...
if exist "%~dp0Cargo.toml" (
    set "PROJET=%~dp0"
    echo  OK : ce fichier est deja dans le dossier du simulateur.
    goto compiler
)
echo  Ce fichier a ete lance seul : telechargement du simulateur depuis GitHub.
echo  Dossier d'installation : %DOSSIER_DEFAUT%
if exist "%DOSSIER_DEFAUT%\Cargo.toml" (
    echo  Le simulateur est deja dans ce dossier : il sera utilise tel quel.
    set "PROJET=%DOSSIER_DEFAUT%"
    goto compiler
)
where git >nul 2>&1
if not errorlevel 1 goto git_present
echo  Installation de Git...
winget install --id Git.Git %WINGET_OPTS%
set "PATH=%ProgramFiles%\Git\cmd;%PATH%"
where git >nul 2>&1
if errorlevel 1 (
    echo  ERREUR : Git n'a pas pu etre installe.
    echo  Telecharge le simulateur a la main : sur GitHub, bouton Code ^> Download ZIP,
    echo  decompresse-le et relance installer.bat depuis ce dossier.
    goto fin_erreur
)
:git_present
echo  Telechargement... ^(si le depot est prive, une fenetre de connexion GitHub va s'ouvrir^)
git clone "%REPO_URL%" "%DOSSIER_DEFAUT%"
if errorlevel 1 goto erreur_reseau
set "PROJET=%DOSSIER_DEFAUT%"

rem ---------------------------------------------------------------------------
:compiler
echo.
echo [6/6] Compilation du simulateur ^(premiere fois : plusieurs minutes^)...
cd /d "%PROJET%"
cargo build --release
if errorlevel 1 goto erreur_compilation
echo  OK : simulateur compile.

rem raccourci sur le Bureau (le Bureau peut etre dans OneDrive : on demande son vrai chemin)
set "CIBLE=%CD%"
powershell -NoProfile -ExecutionPolicy Bypass -Command "$b=[Environment]::GetFolderPath('Desktop'); $s=(New-Object -ComObject WScript.Shell).CreateShortcut((Join-Path $b 'Simulateur Pilomo.lnk')); $s.TargetPath=(Join-Path $env:CIBLE 'lancer.bat'); $s.WorkingDirectory=$env:CIBLE; $s.Description='Simulateur du robot Pilomo'; $s.Save()" >nul 2>&1
if errorlevel 1 (
    echo  ^(le raccourci sur le Bureau n'a pas pu etre cree : lance lancer.bat directement^)
) else (
    echo  Raccourci "Simulateur Pilomo" cree sur le Bureau.
)

echo.
echo  ================================================
echo   Installation terminee
echo  ================================================
echo   Dossier du simulateur : %CD%
echo   Pour le lancer : raccourci "Simulateur Pilomo" ou lancer.bat
echo.
choice /c ON /n /m "Lancer le simulateur maintenant ? (O/N) : "
if errorlevel 2 goto fin
start "" "%CD%\lancer.bat"
goto fin

rem ===========================================================================
rem  Sous-programmes
rem ===========================================================================

rem MSVC_OK est defini si un Visual Studio avec le compilateur C++ x64 est present
:trouver_msvc
set "MSVC_OK="
if not exist "%VSWHERE%" goto :eof
for /f "usebackq delims=" %%i in (`"%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "MSVC_OK=%%i"
goto :eof

rem VS_PATH = dossier d'une installation de Visual Studio quelconque (avec ou sans C++)
:trouver_vs
set "VS_PATH="
if not exist "%VSWHERE%" goto :eof
for /f "usebackq delims=" %%i in (`"%VSWHERE%" -latest -products * -property installationPath`) do set "VS_PATH=%%i"
goto :eof

rem ===========================================================================
:erreur_reseau
echo.
echo  ERREUR : telechargement impossible. Verifie la connexion Internet
echo  ^(sur le reseau de l'IUT, un proxy peut bloquer^), puis relance ce fichier.
goto fin_erreur

:erreur_compilation
echo.
echo  ERREUR : la compilation a echoue.
echo  - Message "os error 4551" ou "strategie de controle d'application" :
echo    c'est Smart App Control ^(voir etape 2^).
echo  - Message "link.exe not found" : redemarre le PC puis relance ce fichier.
echo  - Sinon : envoie une capture du message ci-dessus.
goto fin_erreur

:fin_erreur
echo.
echo  L'installation n'est pas terminee.
pause
exit /b 1

:fin
endlocal
exit /b 0
