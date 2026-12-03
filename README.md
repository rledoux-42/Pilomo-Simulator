# Simulateur Pilomo

Simulateur du robot **Pilomo** (SAÉ du BUT GEII) : ton programme Arduino tourne sur le PC,
et le simulateur reproduit les moteurs 950D, la carte de puissance, les deux capteurs GP2,
les interrupteurs de choc et l'arène.

La documentation complète (commandes de l'arène, fonctions Arduino simulées, tests) est dans
[LISEZMOI.md](LISEZMOI.md).

## Télécharger la version prête à l'emploi (Windows) — recommandé

Va dans **[Releases](../../releases/latest)**, télécharge `Pilomo-Simulateur-vX.Y.Z.zip`,
décompresse-le (clic droit → *Extraire tout*) puis double-clique sur **`pilomo-sim.exe`**.
Rien d'autre à installer : le zip contient un compilateur C++ portable
([llvm-mingw](https://github.com/mstorsjo/llvm-mingw)) qui compile tes `.ino`.

- Au premier lancement, Windows peut afficher « Windows a protégé votre ordinateur » :
  *Informations complémentaires* → *Exécuter quand même* (le programme n'est pas signé).
- Si **Smart App Control** est actif (Windows 11), il peut bloquer le compilateur ou ton programme
  compilé (erreur 4551). Voir plus bas.
- Ouvre tes programmes avec le bouton **Ouvrir…** ; les exemples sont dans le dossier `sketch`.

Les releases sont fabriquées par GitHub Actions
([`.github/workflows/release.yml`](.github/workflows/release.yml)) : onglet **Actions** →
*Release Windows* → **Run workflow**, en indiquant la version (ex. `v0.1.0`), ou en poussant un tag `v*`.
Les tests tournent sur Windows avec le compilateur fourni avant la publication.

## Installer depuis le code source (Windows)

Utile si tu veux modifier le simulateur lui-même.

**Le plus simple** : télécharge uniquement [`installer.bat`](installer.bat)
(bouton *Download raw file*) et double-clique dessus. Il s'occupe de tout :

1. vérifie **Smart App Control** (qui bloquerait la compilation) et te prévient s'il est actif ;
2. installe le **compilateur C++** de Microsoft (Build Tools pour Visual Studio), dont Rust a besoin ;
3. installe **Rust** ;
4. télécharge le simulateur dans `Documents\Pilomo-Simulator` ;
5. le compile et crée un raccourci **« Simulateur Pilomo »** sur le Bureau.

Il utilise `winget`, déjà présent sur Windows 10 et 11 à jour, et demandera une autorisation
administrateur pour le compilateur C++. Compte de 5 à 30 minutes. On peut le relancer sans risque :
ce qui est déjà installé est sauté. S'il est lancé depuis un dossier qui contient déjà le simulateur,
il n'en télécharge pas de nouveau.

**À la main** : installer Rust (rustup) et « Build Tools pour Visual Studio »
(charge de travail « Développement Desktop en C++ »), récupérer le code
(`git clone` ou *Code → Download ZIP*), puis lancer `lancer.bat`.

**Smart App Control** : sous Windows 11, si cette protection est activée, Windows bloque les
programmes compilés sur place (erreur 4551). L'installateur le détecte, mais ne la désactive pas
à ta place : c'est un réglage de sécurité de ton PC.

## Programmes fournis (`sketch/`)

| Fichier | Rôle |
|---|---|
| `sketch.ino` | le robot tourne selon la distance de ses capteurs |
| `longer_mur_droite.ino` | suivi de mur à droite (correcteur PD) |
| `banc_de_test.ino` | rampe, virages, LEDs, afficheur LCD |
| `exemple_simple.ino` | avance à 50 % tant que la voie est libre |

## Tests

`tester.bat` (ou `cargo test`) lance les 47 tests automatiques.
