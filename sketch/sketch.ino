// Programme basique : le robot tourne selon la distance mesuree par ses deux capteurs GP2.
//
//   rien devant            -> tout droit, en s'ecartant doucement du cote le plus proche
//   obstacle a gauche      -> pivote a droite (moteur droit arrete) jusqu'a ce que la voie soit libre
//   obstacle a droite      -> pivote a gauche (moteur gauche arrete) jusqu'a ce que la voie soit libre
//
// Rappel : analogRead d'un GP2 est GRAND quand l'obstacle est PROCHE.

#define MLI_MG 6        // MLI moteur gauche (Timer0)
#define MLI_MD 5        // MLI moteur droit  (Timer0)
#define BP_START 4      // actif a 0
#define GP2_G A7
#define GP2_D A6

#define VITESSE 130         // MLI en ligne droite (0 a 255) : environ 50 %
#define SEUIL_OBSTACLE 170  // au dessus : obstacle a moins de 35 cm environ, on pivote
#define SEUIL_LIBRE 120     // en dessous : la voie est de nouveau libre (environ 45 cm)
#define CORRECTION 40       // ralentissement maximum d'un moteur pour s'ecarter d'un mur lointain

int capteurG;
int capteurD;

void setup() {
  // MLI a 7,8 kHz sur D5 et D6 (attention : delay() va alors 8 fois plus vite)
  TCCR0B = TCCR0B & B11111000 | B00000010;

  Serial.begin(9600);
  pinMode(MLI_MG, OUTPUT);
  pinMode(MLI_MD, OUTPUT);
  pinMode(BP_START, INPUT_PULLUP);
  moteurs(0, 0);

  while (digitalRead(BP_START) == HIGH);   // attente du BP start
}

void loop() {
  lireCapteurs();

  if (capteurG > SEUIL_OBSTACLE || capteurD > SEUIL_OBSTACLE) {
    // Obstacle proche : on choisit UNE fois le sens du virage (cote oppose a l'obstacle le plus proche)
    // et on le garde jusqu'a ce que les deux capteurs soient degages. Sans cela, le robot hesiterait
    // entre gauche et droite dans un coin.
    bool versLaDroite = (capteurG > capteurD);
    Serial.println(versLaDroite ? "Obstacle a gauche : pivot a droite" : "Obstacle a droite : pivot a gauche");
    do {
      if (versLaDroite) moteurs(VITESSE, 0);
      else              moteurs(0, VITESSE);
      delay(80);                      // 80 / 8 = 10 ms reels
      lireCapteurs();
    } while (capteurG > SEUIL_LIBRE || capteurD > SEUIL_LIBRE);
  } else {
    // Voie libre : tout droit, avec une petite correction proportionnelle a ce que voit chaque capteur.
    // Le moteur du cote oppose au mur ralentit un peu, ce qui ecarte le robot du mur.
    int freinD = map(constrain(capteurG, 60, SEUIL_OBSTACLE), 60, SEUIL_OBSTACLE, 0, CORRECTION);
    int freinG = map(constrain(capteurD, 60, SEUIL_OBSTACLE), 60, SEUIL_OBSTACLE, 0, CORRECTION);
    moteurs(VITESSE - freinG, VITESSE - freinD);
  }

  delay(80);   // 10 ms reels entre deux mesures
}

void lireCapteurs() {
  capteurG = analogRead(GP2_G);
  capteurD = analogRead(GP2_D);
}

// Regle les deux moteurs (valeurs MLI de 0 a 255).
void moteurs(int mliG, int mliD) {
  analogWrite(MLI_MG, mliG);
  analogWrite(MLI_MD, mliD);
}
