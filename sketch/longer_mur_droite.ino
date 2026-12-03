// Suivi de mur a droite.
//
// Le robot garde un mur (ou une bordure) a sa droite et le longe a distance constante.
// Il utilise ses deux capteurs GP2 :
//   - le capteur DROIT (oriente vers l'avant-droite) mesure l'ecart avec le mur ;
//   - le capteur GAUCHE (oriente vers l'avant-gauche) surveille ce qui arrive devant.
//
// Comportement :
//   mur a droite a bonne distance  -> tout droit
//   trop pres du mur               -> s'ecarte (vire a gauche)
//   trop loin du mur               -> se rapproche (vire a droite)
//   plus de mur a droite           -> tourne a droite pour retrouver le mur (coin sortant)
//   obstacle devant / coin rentrant -> pivote a gauche sur place
//   choc contre un obstacle         -> pivote a gauche pour se degager
//
// Le reglage se fait par un correcteur "proportionnel + derive" (PD) sur la mesure du capteur droit.
// Rappel : analogRead d'un GP2 est GRAND quand l'obstacle est PROCHE.
//
// Limite : le robot ne peut pas reculer (un seul transistor par moteur). S'il percute un obstacle
// de face, aucun pivot ne peut le degager. Les obstacles qui depassent du mur sont les plus difficiles :
// leur face n'est vue que tard par les capteurs orientes a 20 degres.

#define MLI_MG 6        // MLI moteur gauche (Timer0)
#define MLI_MD 5        // MLI moteur droit  (Timer0)
#define BP_START 4      // actif a 0
#define CHOCS 3         // interrupteurs de choc, actifs a 0
#define GP2_G A7
#define GP2_D A6

// ---------- Reglages ----------
// Regle pour un reducteur 50:1 et des roues de 70 mm (environ 0,35 m/s).
// Avec un autre reducteur, adapte VITESSE pour garder a peu pres la meme allure :
//   100:1 -> 220      148:1 -> 255      11:1 -> deconseille (beaucoup trop rapide)
#define VITESSE      120   // MLI en ligne droite (0 a 255)
#define CONSIGNE     175   // mesure du capteur droit quand le robot est a la bonne distance du mur
#define KP           0.8   // gain proportionnel : force de la correction
#define KD           3.0   // gain derive : amortit les oscillations
#define SEUIL_PERDU  110   // capteur droit en dessous : plus de mur a droite
#define SEUIL_DEVANT 230   // capteur gauche au dessus : obstacle devant (environ 25 cm)
#define SEUIL_COIN   420   // capteur droit au dessus : mur droit tout pres (coin rentrant)

// Le Timer0 est regle sur 7,8 kHz : delay() va 8 fois plus vite.
#define FACTEUR_TEMPS 8

int capteurG;
int capteurD;
int erreurPrecedente = 0;

void setup() {
  TCCR0B = TCCR0B & B11111000 | B00000010;   // MLI a 7,8 kHz sur D5 et D6

  Serial.begin(9600);
  pinMode(MLI_MG, OUTPUT);
  pinMode(MLI_MD, OUTPUT);
  pinMode(BP_START, INPUT_PULLUP);
  pinMode(CHOCS, INPUT_PULLUP);
  moteurs(0, 0);

  Serial.println("Suivi de mur a droite : appuie sur start");
  while (digitalRead(BP_START) == HIGH);
}

void loop() {
  lireCapteurs();

  if (digitalRead(CHOCS) == LOW) {
    // ---- Choc (souvent un coin que les capteurs n'ont pas vu) : pivot a gauche pour se degager ----
    Serial.println("Choc : pivot a gauche");
    moteurs(0, VITESSE);
    attendre(400);
    erreurPrecedente = 0;
  }
  else if (capteurG > SEUIL_DEVANT || capteurD > SEUIL_COIN) {
    // ---- Obstacle devant ou coin rentrant : pivot a gauche jusqu'a degager l'avant ----
    Serial.println("Obstacle devant : pivot a gauche");
    moteurs(0, VITESSE);
    do {
      attendre(10);
      lireCapteurs();
    } while (capteurG > SEUIL_DEVANT - 40 || capteurD > SEUIL_COIN - 60);
    erreurPrecedente = 0;
  }
  else if (capteurD < SEUIL_PERDU) {
    // ---- Plus de mur a droite : on tourne a droite pour le retrouver ----
    moteurs(VITESSE, VITESSE / 3);
    erreurPrecedente = 0;
  }
  else {
    // ---- Mur a droite : correcteur PD ----
    // erreur > 0 : trop pres du mur -> il faut aller a gauche
    int erreur = capteurD - CONSIGNE;
    int derive = erreur - erreurPrecedente;
    erreurPrecedente = erreur;

    int correction = KP * erreur + KD * derive;
    moteurs(VITESSE - correction, VITESSE + correction);
  }

  attendre(20);   // une mesure toutes les 20 ms environ
}

void lireCapteurs() {
  capteurG = analogRead(GP2_G);
  capteurD = analogRead(GP2_D);
}

// Regle les deux moteurs (valeurs MLI, limitees entre 0 et 255).
void moteurs(int mliG, int mliD) {
  analogWrite(MLI_MG, constrain(mliG, 0, 255));
  analogWrite(MLI_MD, constrain(mliD, 0, 255));
}

// Attend un temps reel en millisecondes (compense le Timer0 modifie).
void attendre(unsigned long ms) {
  delay(ms * FACTEUR_TEMPS);
}
