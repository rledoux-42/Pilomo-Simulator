# Simulateur Pilomo

Simulateur du robot **Pilomo** (SAÉ du BUT GEII) : ton programme Arduino tourne sur le PC,
et le simulateur reproduit les moteurs 950D, la carte de puissance, les deux capteurs GP2,
les interrupteurs de choc et l'arène.

La documentation complète (commandes de l'arène, fonctions Arduino simulées, tests) est dans
[LISEZMOI.md](LISEZMOI.md).

## Installer sur un nouvel ordinateur (Windows)

1. **Rust** : installer `rustup` depuis rust-lang.org (choix par défaut).
2. **Compilateur C++** : « Build Tools pour Visual Studio », charge de travail
   « Développement Desktop en C++ » (ou `g++` de MSYS2 dans le PATH).
   Le simulateur s'en sert pour compiler ton `.ino` à chaque sauvegarde.
3. **Récupérer le code** : `git clone https://github.com/rledoux-42/pilomo-simulator`
   (ou bouton *Code → Download ZIP* sur GitHub).
4. Double-clic sur **`lancer.bat`**. La première compilation prend plusieurs minutes.

**Smart App Control** : sous Windows 11, si cette protection est activée, Windows bloque les
programmes compilés sur place (erreur 4551). Il faut alors la désactiver, ou utiliser WSL.

## Programmes fournis (`sketch/`)

| Fichier | Rôle |
|---|---|
| `sketch.ino` | le robot tourne selon la distance de ses capteurs |
| `longer_mur_droite.ino` | suivi de mur à droite (correcteur PD) |
| `banc_de_test.ino` | rampe, virages, LEDs, afficheur LCD |
| `exemple_simple.ino` | avance à 50 % tant que la voie est libre |

## Tests

`tester.bat` (ou `cargo test`) lance les 47 tests automatiques.
