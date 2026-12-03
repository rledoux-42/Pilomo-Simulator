// Banc de test pour le simulateur Pilomo.
// Il fait travailler tout ce que le simulateur sait simuler : MLI, capteurs GP2,
// BP start, chocs, LEDs, afficheur LCD et moniteur serie.
//
// Deroulement apres appui sur le BP start :
//   1) rampe : les deux moteurs montent a 100 % puis redescendent
//   2) virage a droite (moteur gauche seul), puis virage a gauche (moteur droit seul)
//   3) avance a 50 % jusqu'a voir un obstacle, puis arret
//   4) attente d'un nouvel appui sur le BP start
// (Ce n'est pas le programme "se balader" : celui-la reste a ecrire par toi.)

#include <Wire.h>
#include <LiquidCrystal_I2C.h>

#define MLI_MG 6        // MLI moteur gauche (Timer0)
#define MLI_MD 5        // MLI moteur droit  (Timer0)
#define BP_START 4      // actif a 0
#define CHOCS 3         // actif a 0
#define GP2_G A7
#define GP2_D A6
#define LED_G A2
#define LED_D A3

#define SEUIL_OBSTACLE 300   // valeur brute de analogRead : plus c'est grand, plus c'est proche

// Le Timer0 est regle sur 7,8 kHz : delay() va 8 fois plus vite, on compense ici.
#define FACTEUR_TEMPS 8UL

LiquidCrystal_I2C lcd(0x27, 16, 2);

int capteurG = 0;
int capteurD = 0;

void setup() {
  TCCR0B = TCCR0B & B11111000 | B00000010;   // MLI a 7,8 kHz sur D5 et D6

  Serial.begin(9600);
  pinMode(MLI_MG, OUTPUT);
  pinMode(MLI_MD, OUTPUT);
  pinMode(LED_G, OUTPUT);
  pinMode(LED_D, OUTPUT);
  pinMode(BP_START, INPUT_PULLUP);
  pinMode(CHOCS, INPUT_PULLUP);
  moteurs(0, 0);

  lcd.init();
  lcd.backlight();
  Serial.println("=== Banc de test Pilomo ===");
}

void loop() {
  afficher("Pret", "Appuie sur start");
  Serial.println("Attente du BP start...");
  while (digitalRead(BP_START) == HIGH) {
    lireCapteurs();          // les LEDs suivent les capteurs meme a l'arret
  }

  // ---- 1) rampe ----
  afficher("1) Rampe", "0 -> 100 -> 0 %");
  Serial.println("1) Rampe");
  for (int pc = 0; pc <= 100; pc += 20) {
    if (!rouler(pc, pc, 150)) return;
  }
  for (int pc = 80; pc >= 0; pc -= 20) {
    if (!rouler(pc, pc, 150)) return;
  }
  pause(500);

  // ---- 2) virages ----
  afficher("2) Virages", "droite puis gauche");
  Serial.println("2) Virage a droite (moteur gauche seul)");
  if (!rouler(60, 0, 400)) return;
  pause(300);
  Serial.println("2) Virage a gauche (moteur droit seul)");
  if (!rouler(0, 60, 400)) return;
  pause(300);

  // ---- 3) avance jusqu'a un obstacle ----
  afficher("3) Avance 50 %", "jusqu'a obstacle");
  Serial.println("3) Avance jusqu'a un obstacle");
  unsigned long debut = millis();
  while (rouler(50, 50, 100)) {
    Serial.print("G=");
    Serial.print(capteurG);
    Serial.print("  D=");
    Serial.println(capteurD);
  }
  unsigned long duree = (millis() - debut) / FACTEUR_TEMPS;
  Serial.print("Arret apres ");
  Serial.print(duree);
  Serial.println(" ms");
}

// Regle les deux moteurs, en pourcentage (0 a 100).
void moteurs(int pcG, int pcD) {
  analogWrite(MLI_MG, map(pcG, 0, 100, 0, 255));
  analogWrite(MLI_MD, map(pcD, 0, 100, 0, 255));
}

// Lit les deux GP2 et allume la LED du cote ou un obstacle est proche.
void lireCapteurs() {
  capteurG = analogRead(GP2_G);
  capteurD = analogRead(GP2_D);
  digitalWrite(LED_G, capteurG > SEUIL_OBSTACLE);
  digitalWrite(LED_D, capteurD > SEUIL_OBSTACLE);
}

// Roule pendant `ms` millisecondes en surveillant capteurs et chocs.
// Renvoie false (moteurs arretes) si un obstacle ou un choc est detecte.
bool rouler(int pcG, int pcD, unsigned long ms) {
  moteurs(pcG, pcD);
  unsigned long fin = millis() + ms * FACTEUR_TEMPS;
  while (millis() < fin) {
    lireCapteurs();
    bool choc = (digitalRead(CHOCS) == LOW);
    if (choc || capteurG > SEUIL_OBSTACLE || capteurD > SEUIL_OBSTACLE) {
      moteurs(0, 0);
      if (choc) {
        afficher("STOP", "choc !");
        Serial.println(">> Arret : choc");
      } else {
        afficher("STOP", capteurG > capteurD ? "obstacle gauche" : "obstacle droite");
        Serial.println(capteurG > capteurD ? ">> Arret : obstacle a gauche" : ">> Arret : obstacle a droite");
      }
      pause(1500);
      return false;
    }
  }
  return true;
}

// Attend `ms` millisecondes reelles, moteurs arretes.
void pause(unsigned long ms) {
  moteurs(0, 0);
  delay(ms * FACTEUR_TEMPS);
}

void afficher(const char *ligne1, const char *ligne2) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(ligne1);
  lcd.setCursor(0, 1);
  lcd.print(ligne2);
}
