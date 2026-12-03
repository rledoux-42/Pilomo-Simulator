# Simulateur Pilomo

Fait tourner ton programme Arduino (carte commande) sur le PC et simule le robot :
moteurs 950D (RE-385 + réducteur), carte de puissance, deux capteurs GP2, chocs, arène.

## Lancer

**Version téléchargée (release)** : double-clique sur `pilomo-sim.exe`. Le dossier `compilateur`
à côté sert à compiler tes programmes : ne le déplace pas et ne le supprime pas.

**Depuis le code source** : double-clique sur `lancer.bat`, ou dans un terminal :

    cargo run --release

La première compilation prend plusieurs minutes (téléchargement des bibliothèques), les suivantes quelques secondes.

Ordre de recherche du compilateur C++ : variable `PILOMO_COMPILATEUR` (chemin d'un `clang++`),
puis dossier `compilateur` à côté de l'exécutable, puis Visual Studio, puis `g++` / `clang++` du PATH.

## Tester ton programme

Tout se fait dans la barre « Programme Arduino », sans fermer le simulateur :

- **Ouvrir…** : choisis ton fichier `.ino` (il peut être n'importe où sur le PC).
- **Recharger à chaque sauvegarde** (coché par défaut) : dès que tu enregistres le fichier dans ton éditeur,
  il est recompilé et la simulation repart avec la nouvelle version.
- **Recompiler et relancer** : la même chose à la demande.
- **Redémarrer** : relance `setup()` et remet le robot au départ, sans recompiler.
- En cas d'erreur de compilation, une fenêtre affiche les messages avec les numéros de ligne,
  et l'ancienne version continue de tourner.

Le simulateur a besoin d'un compilateur C++ sur le PC : celui de Visual Studio (Build Tools, charge de travail C++)
ou `g++` dans le PATH.

## Ce qui est simulé côté Arduino

| Fonction | Remarque |
|---|---|
| `pinMode`, `digitalRead`, `digitalWrite` | |
| `analogRead` | A7 = GP2 gauche, A6 = GP2 droit (modifiable dans « Brochage ») |
| `analogWrite` | D6 = MLI moteur gauche, D5 = MLI moteur droit |
| `TCCR0B`, `TCCR1B`, `TCCR2B` | le prédiviseur change la fréquence MLI **et** la vitesse de `delay()`/`millis()` (Timer0), comme sur la vraie carte |
| `delay`, `millis`, `micros`, `delayMicroseconds` | en temps simulé |
| `Serial` | affiché dans « Moniteur série ». Le débit de `Serial.begin()` est respecté : à 9600 bauds un caractère prend ~1 ms, et `print()` bloque quand le tampon de 64 octets est plein. Beaucoup de `Serial.print` dans `loop()` la ralentissent donc autant que sur la vraie carte |
| `SoftwareSerial` | module Bluetooth HC-05 : champ « Bluetooth HC-05 » |
| `LiquidCrystal_I2C`, `Servo` | afficheur et angle montrés dans la fenêtre |

Côté robot, deux réglages rapprochent la simulation de ta carte : **GP2Y0A02 (20–150 cm)** dans « Capteurs GP2 » (courbe d = 62,3 × V^-1,07 mesurée en TP) et **Écart entre les moteurs** (ex. moteur droit à 98 %) sous la batterie.

Non simulé : `String`, les interruptions, l'EEPROM, les autres registres.

## Hypothèses à vérifier sur le vrai robot

- BP start sur D4 et chocs sur D3, **actifs à 0** (case à décocher dans « Brochage » sinon).
- Diamètre des roues 70 mm, voie 180 mm, réduction 50:1 : valeurs par défaut, réglables.
- Modèle de GP2 : GP2Y0A21 par défaut.
- Le modèle moteur vient de la fiche technique du RE-385 ; les frottements sont estimés.
  Le simulateur sert à valider la logique du programme, pas à prédire les vitesses exactes.

## Utiliser l'arène

| Action | Comment |
|---|---|
| Pause / lecture | **barre d'espace** |
| Déplacer le robot | le glisser (s'il est sur sa position de départ, le départ suit) |
| Tourner le robot ou le départ | glisser la poignée **⟳** devant lui, ou molette au-dessus (Maj : pas de 15°) |
| Position de départ | fantôme vert en pointillés « DÉPART », ou panneau « Position de départ » à gauche |
| Ajouter un obstacle | double-clic dans le vide, clic droit, ou boutons Bloc / Cylindre / Mur |
| Modifier un obstacle | cliquer dessus : poignée **⟳** pour tourner, carré jaune pour redimensionner, panneau jaune à gauche pour les valeurs exactes |
| Supprimer / dupliquer | touche Suppr / Ctrl+D, ou clic droit |
| Désélectionner | Échap |

L'aide qui s'affiche sous l'arène change selon ce que survole la souris.
Si le robot se retrouve dans un obstacle ou hors de l'arène, il est automatiquement poussé vers la place libre la plus proche.

## Tests automatiques

Double-clique sur `tester.bat` (ou `cargo test`) : 47 tests vérifient le simulateur.

- **Physique** (`src\sim.rs`) : ligne droite, virages, vitesse selon la MLI et la réduction, roue libre,
  courant de démarrage, bordures infranchissables, chocs.
- **Obstacles** : rectangles tournés et cylindres, robot dégagé s'il est coincé, anciens réglages toujours lisibles.
- **Capteurs** : courbe des GP2, repli en dessous de la distance mini, distance mesurée, conversion `analogRead`.
- **Timers** (`src\bridge.rs`) : fréquence MLI selon `TCCR0B`, `TCCR1B`, `TCCR2B`.
- **Lecture du `.ino`** (`src\sketch.rs`) : génération automatique des prototypes.
- **Bout en bout** (`src\main.rs`) : un vrai programme Arduino est compilé, chargé, exécuté puis rechargé à chaud.

## Programmes fournis (dossier `sketch`)

- `sketch.ino` : le robot tourne selon la distance de ses capteurs.
- `banc_de_test.ino` : rampe, virages, avance jusqu'à un obstacle, LEDs, LCD.
- `exemple_simple.ino` : avance à 50 % tant que la voie est libre.

## Organisation

- `sketch\sketch.ino` : programme d'exemple
- `arduino\` : le faux `Arduino.h` et les fausses bibliothèques (intégrés à l'exécutable)
- `src\sim.rs` : physique (moteurs, robot, capteurs)
- `src\sketch.rs` : compilation du `.ino` en bibliothèque chargée à chaud
- `src\bridge.rs` : lien entre le programme Arduino et la simulation
- `src\ui.rs` : interface (réglages, courbes, console)
- `src\ui\arena.rs` : arène et édition à la souris
