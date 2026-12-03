// Programme d'exemple pour le simulateur Pilomo.
// BP start -> les deux moteurs a 50 % tant que l'espace est libre devant, puis arret.
// (Le programme "se balader" est a ecrire par toi a partir de l'organigramme.)

#define MLI_MG 6        // MLI moteur gauche (Timer0)
#define MLI_MD 5        // MLI moteur droit  (Timer0)
#define BP_START 4
#define GP2_G A7        // capteur de distance gauche
#define GP2_D A6        // capteur de distance droit

#define SEUIL_OBSTACLE 300   // valeur brute de analogRead (0 a 1023) : plus c'est grand, plus c'est proche

void setup() {
  // MLI a 7,8 kHz sur D5 et D6.
  // Attention : cela accelere aussi delay() et millis() d'un facteur 8.
  TCCR0B = TCCR0B & B11111000 | B00000010;

  Serial.begin(9600);
  pinMode(MLI_MG, OUTPUT);
  pinMode(MLI_MD, OUTPUT);
  pinMode(BP_START, INPUT_PULLUP);
  analogWrite(MLI_MG, 0);
  analogWrite(MLI_MD, 0);

  Serial.println("Attente du BP start...");
  while (digitalRead(BP_START) == HIGH);   // bouton actif a 0
  Serial.println("Depart !");
}

void loop() {
  int dg = analogRead(GP2_G);
  int dd = analogRead(GP2_D);

  if (dg > SEUIL_OBSTACLE || dd > SEUIL_OBSTACLE) {
    arreter();
  } else {
    avancer(127);          // 127 / 255 = 50 %
  }

  Serial.print("G=");
  Serial.print(dg);
  Serial.print("  D=");
  Serial.println(dd);
  delay(800);              // 800 / 8 = 100 ms reels (Timer0 modifie)
}

void avancer(int mli) {
  analogWrite(MLI_MG, mli);
  analogWrite(MLI_MD, mli);
}

void arreter() {
  analogWrite(MLI_MG, 0);
  analogWrite(MLI_MD, 0);
}
