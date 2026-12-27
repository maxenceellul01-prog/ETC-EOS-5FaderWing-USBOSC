
#include <NativeEthernet.h>
#include <NativeEthernetUdp.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <EEPROM.h>

// =====================================================
// CONFIGURATION GENERALE
// =====================================================
// IMPORTANT : Arduino IDE > Tools > USB Type > Serial (Teensy 4.1).
// Le port USB Serial est reserve exclusivement au protocole ETC OSC.
// Eos detecte automatiquement le peripherique : aucun choix manuel de COM dans Eos.

#define LARGEUR_ECRAN 128
#define HAUTEUR_ECRAN 64

#define ADRESSE_OLED 0x3C
#define ADRESSE_MULTIPLEXEUR 0x70

#define NOMBRE_OLED 6
#define NOMBRE_FADERS 5
#define NOMBRE_BOUTONS 15

#define MAX_PAGES_OSC 100
#define DELAI_SCAN_PAGE 650
#define DELAI_CHARGEMENT_PAGE 250

Adafruit_SSD1306 display(
  LARGEUR_ECRAN,
  HAUTEUR_ECRAN,
  &Wire,
  -1
);

bool ecranOK[NOMBRE_OLED] = {
  false, false, false, false, false, false
};

// =====================================================
// MULTIPLEXEUR I2C
// =====================================================

void selectionnerCanal(uint8_t canal) {

  if (canal > 7) return;

  Wire.beginTransmission(ADRESSE_MULTIPLEXEUR);
  Wire.write(1 << canal);
  Wire.endTransmission();
}

// =====================================================
// ETHERNET
// =====================================================

byte mac[] = {
  0x04, 0xAA, 0xBB, 0xCC, 0xDE, 0x02
};

IPAddress ip(169, 254, 10, 10);
IPAddress dns(0, 0, 0, 0);
IPAddress gateway(0, 0, 0, 0);
IPAddress subnet(255, 255, 0, 0);

IPAddress eosIP(169, 254, 10, 1);

// Parametres configurables depuis la page web (sauvegardes en EEPROM).
uint16_t PORT_EOS = 8000;       // Port UDP de destination sur la console EOS
uint16_t PORT_TEENSY = 8001;   // Port UDP d'ecoute du Teensy

EthernetUDP Udp;
EthernetServer serveurWeb(80);
bool serveurWebDemarre = false;

// =====================================================
// TRANSPORT OSC : AUTO (USB ETC OSC prioritaire, sinon UDP Ethernet)
// =====================================================
enum TransportOSC : uint8_t { TRANSPORT_AUCUN, TRANSPORT_USB, TRANSPORT_ETHERNET };
TransportOSC transportOSC = TRANSPORT_AUCUN;
// Vrai uniquement apres reception effective de ETCOSC? sur USB.
volatile bool handshakeUSBValide = false;

// Teensy 4.1 : Serial = USB CDC (Tools > USB Type > Serial).
// Serial1 est reserve aux diagnostics (TX1/RX1, broches 1/0).
const uint8_t SLIP_END = 0xC0;
const uint8_t SLIP_ESC = 0xDB;
const uint8_t SLIP_ESC_END = 0xDC;
const uint8_t SLIP_ESC_ESC = 0xDD;
uint8_t paquetUSB[512];
size_t longueurUSB = 0;
bool trameUSBEnCours = false;
bool echappementUSB = false;

// Declarations anticipees : ces objets sont definis plus bas dans le sketch.
extern bool balayageTermine;
extern bool balayageDemarreApresConnexion;
extern bool affichageSuspenduPendantScan;
extern uint8_t nombrePagesDisponibles;
extern char noms[NOMBRE_FADERS][64];
extern float niveaux[NOMBRE_FADERS];
void traiterMessageOSC(byte *paquet, int taille);

bool transportDisponible() {
  return transportOSC != TRANSPORT_AUCUN;
}

void definirTransport(uint8_t nouveau) {
  // uint8_t evite un probleme de prototypes automatiques Arduino avec les enums.
  if (transportOSC == (TransportOSC)nouveau) return;
  transportOSC = (TransportOSC)nouveau;
  // Un changement de transport impose une nouvelle detection des pages EOS.
  balayageTermine = false;
  balayageDemarreApresConnexion = false;
  affichageSuspenduPendantScan = true;
  nombrePagesDisponibles = 0;
  for (uint8_t i = 0; i < NOMBRE_FADERS; i++) {
    noms[i][0] = '\0';
    niveaux[i] = -1.0f;
  }
  Serial1.print("Transport OSC actif : ");
  if (nouveau == TRANSPORT_USB) Serial1.println("USB ETC OSC");
  else if (nouveau == TRANSPORT_ETHERNET) Serial1.println("Ethernet UDP");
  else Serial1.println("aucun");
}

// Envoie une trame OSC binaire au transport actif. USB utilise SLIP.
void envoyerPaquetOSC(const uint8_t *donnees, size_t longueur) {
  if (!transportDisponible() || longueur == 0) return;

  if (transportOSC == TRANSPORT_ETHERNET) {
    Udp.beginPacket(eosIP, PORT_EOS);
    Udp.write(donnees, longueur);
    Udp.endPacket();
    return;
  }

  if (transportOSC == TRANSPORT_USB) {
    Serial.write(SLIP_END);
    for (size_t i = 0; i < longueur; i++) {
      uint8_t b = donnees[i];
      if (b == SLIP_END) {
        Serial.write(SLIP_ESC);
        Serial.write(SLIP_ESC_END);
      } else if (b == SLIP_ESC) {
        Serial.write(SLIP_ESC);
        Serial.write(SLIP_ESC_ESC);
      } else {
        Serial.write(b);
      }
    }
    Serial.write(SLIP_END);
  }
}

// =====================================================
// HANDSHAKE ETC : machine d'etat COPIEE du sketch de test valide
// =====================================================
// Cette machine d'etat est volontairement independante du decodeur OSC.
// Elle reprend le comportement du test autonome octet par octet.
static const char ETC_TEST_HANDSHAKE[] = "ETCOSC?";
static const uint8_t ETC_TEST_HANDSHAKE_LEN = sizeof(ETC_TEST_HANDSHAKE) - 1;

static uint8_t etcTestMatchIndex = 0;
static bool etcTestInSlipFrame = false;
static bool etcTestEscaped = false;

// Recherche de la signature dans les octets utiles, comme dans le sketch
// autonome valide. La fonction renvoie true uniquement quand la requete
// complete a ete reconnue et que la reponse SLIP("OK") a ete envoyee.
bool traiterOctetHandshakeDecode(uint8_t c) {
  if (c == (uint8_t)ETC_TEST_HANDSHAKE[etcTestMatchIndex]) {
    etcTestMatchIndex++;
    if (etcTestMatchIndex >= ETC_TEST_HANDSHAKE_LEN) {
      etcTestMatchIndex = 0;

      Serial.write(SLIP_END);
      Serial.write((const uint8_t *)"OK", 2);
      Serial.write(SLIP_END);
      Serial.flush();

      Serial1.println("ETC USB : ETCOSC? reconnu, OK SLIP emis.");
      handshakeUSBValide = true;
      definirTransport(TRANSPORT_USB);
      return true;
    }
  } else {
    etcTestMatchIndex = (c == (uint8_t)ETC_TEST_HANDSHAKE[0]) ? 1 : 0;
  }
  return false;
}

// Copie de la machine de reception du test autonome confirme fonctionnel.
// Elle accepte une commande encapsulee SLIP ou du texte ASCII brut.
bool recevoirOctetHandshake(uint8_t c) {
  if (c == SLIP_END) {
    etcTestInSlipFrame = true;
    etcTestEscaped = false;
    return false;
  }

  if (etcTestInSlipFrame) {
    if (etcTestEscaped) {
      etcTestEscaped = false;
      if (c == SLIP_ESC_END) {
        return traiterOctetHandshakeDecode(SLIP_END);
      } else if (c == SLIP_ESC_ESC) {
        return traiterOctetHandshakeDecode(SLIP_ESC);
      } else {
        return false;
      }
    }

    if (c == SLIP_ESC) {
      etcTestEscaped = true;
      return false;
    }

    return traiterOctetHandshakeDecode(c);
  }

  return traiterOctetHandshakeDecode(c);
}

void recevoirOctetOSCUSB(uint8_t c) {
  if (c == SLIP_END) {
    if (trameUSBEnCours && longueurUSB > 0) {
      traiterMessageOSC(paquetUSB, (int)longueurUSB);
    }
    trameUSBEnCours = true;
    echappementUSB = false;
    longueurUSB = 0;
    return;
  }

  if (!trameUSBEnCours) return;

  if (echappementUSB) {
    echappementUSB = false;
    if (c == SLIP_ESC_END) c = SLIP_END;
    else if (c == SLIP_ESC_ESC) c = SLIP_ESC;
    else {
      trameUSBEnCours = false;
      longueurUSB = 0;
      return;
    }
  } else if (c == SLIP_ESC) {
    echappementUSB = true;
    return;
  }

  if (longueurUSB < sizeof(paquetUSB)) {
    paquetUSB[longueurUSB++] = c;
  } else {
    trameUSBEnCours = false;
    longueurUSB = 0;
    echappementUSB = false;
  }
}


void traiterReceptionUSB() {
  // Avant le handshake, le flux USB est reserve a la detection ETCOSC?.
  // Apres validation, le meme port USB transporte exclusivement les paquets OSC.
  while (Serial.available() > 0) {
    int value = Serial.read();
    if (value < 0) continue;

    const uint8_t b = (uint8_t)value;

    if (!handshakeUSBValide) {
      // Le handshake reste ecoute meme si Ethernet a deja ete selectionne.
      // Il n'est jamais conditionne par l'etat du transport courant.
      if (recevoirOctetHandshake(b)) {
        // Ne jamais injecter les octets ETCOSC? dans le decodeur OSC.
        longueurUSB = 0;
        trameUSBEnCours = false;
        echappementUSB = false;

        // Le handshake valide verrouille le transport USB.
        Udp.stop();
        serveurWebDemarre = false;
      }
      // Tant que le handshake n'est pas valide, ignorer le reste du flux.
      continue;
    }

    // Handshake termine : seul le decodeur SLIP OSC traite les octets entrants.
    recevoirOctetOSCUSB(b);
  }
}

void actualiserTransportOSC() {
  // Seul le handshake ETCOSC? valide selectionne le transport USB.
  // Tant qu'il n'a pas ete recu, Ethernet reste disponible.
  if (!handshakeUSBValide) {
    if (Ethernet.linkStatus() == LinkON) {
      definirTransport(TRANSPORT_ETHERNET);
    } else if (transportOSC == TRANSPORT_ETHERNET) {
      definirTransport(TRANSPORT_AUCUN);
    }
  }
}

const uint32_t SIGNATURE_CONFIG_RESEAU = 0x46573546UL; // "FW5F" - format avec IP EOS
struct ConfigurationReseau {
  uint32_t signature;
  byte ip[4];
  byte masque[4];
  byte ipEOS[4];
  uint16_t portEcoute;
  uint16_t portDestination;
};

// Etat de la liaison physique RJ45. Le balayage OSC ne demarre
// que lorsque le lien Ethernet est present et stable.
bool reseauRJ45Disponible = false;
bool balayageDemarreApresConnexion = false;
unsigned long debutDetectionLien = 0;
const unsigned long DELAI_STABILITE_LIEN = 500;

// =====================================================
// DONNEES DES FADERS EOS
// =====================================================

float niveaux[NOMBRE_FADERS] = {
  -1, -1, -1, -1, -1
};

char noms[NOMBRE_FADERS][64];

// =====================================================
// FADERS ANALOGIQUES PHYSIQUES
// =====================================================

const uint8_t brochesFaders[NOMBRE_FADERS] = {
  A0, A1, A2, A3, A6
};

int valeursBrutesFaders[NOMBRE_FADERS] = {
  0, 0, 0, 0, 0
};

// Pourcentage OLED calcule depuis la position physique, independamment d'EOS.
int dernierPourcentageOLED[NOMBRE_FADERS] = { -1, -1, -1, -1, -1 };
bool oledFaderAActualiser[NOMBRE_FADERS] = { false, false, false, false, false };

void afficherOLED(uint8_t index);
void actualiserOLEDPhysiques();

float valeursEnvoyeesFaders[NOMBRE_FADERS] = {
  -1, -1, -1, -1, -1
};

const int RESOLUTION_FADER = 4095;

// Zone morte de 1,5 %
const float DEADBAND_FADER = 0.015;

// Lecture toutes les 10 ms
const unsigned long INTERVALLE_LECTURE_FADERS = 10;

// Moyenne de 8 lectures
const int NOMBRE_LECTURES_FADER = 8;

unsigned long derniereLectureFaders = 0;

// =====================================================
// MOTEURS FADERS 1, 2, 3, 4 ET 5 - INTEGRATION PROGRESSIVE
// =====================================================
// Le potentiometre du fader 1 est deja raccorde sur A0.
// TB6612FNG : PWMA=2, AIN1=3, AIN2=4, STBY=5.
// Les boutons FIRE et STOP utilisent les broches du nouveau code
// (11 et 10) : aucun ancien brochage de bouton n'est reutilise.

const uint8_t PIN_POTENTIOMETRE_FADER1 = A0;
const uint8_t PIN_PWMA = 2;
const uint8_t PIN_AIN1 = 3;
const uint8_t PIN_AIN2 = 4;
const uint8_t PIN_STBY = 5;  // STBY commun aux deux canaux du TB6612FNG

// Deuxieme canal moteur : brochage du tableau transmis.
// Le potentiometre du fader 2 est deja raccorde sur A1.
const uint8_t PIN_PWMB = 6;
const uint8_t PIN_BIN1 = 24;
const uint8_t PIN_BIN2 = 25;
const uint8_t PIN_POTENTIOMETRE_FADER2 = A1;

// Troisieme canal moteur selon le tableau de brochage transmis.
// Le potentiometre du fader 3 est raccorde sur A2.
const uint8_t PIN_PWMC = 7;
const uint8_t PIN_CIN1 = 26;
const uint8_t PIN_CIN2 = 27;
const uint8_t PIN_POTENTIOMETRE_FADER3 = A2;

// Quatrieme moteur selon le tableau de brochage transmis.
const uint8_t PIN_PWMD = 8;
const uint8_t PIN_DIN1 = 28;
const uint8_t PIN_DIN2 = 29;
const uint8_t PIN_POTENTIOMETRE_FADER4 = A3;

// Cinquieme moteur selon le tableau de brochage transmis.
// Le potentiometre du fader 5 est raccorde sur A6.
const uint8_t PIN_PWME = 9;
const uint8_t PIN_EIN1 = 30;
const uint8_t PIN_EIN2 = 31;
const uint8_t PIN_POTENTIOMETRE_FADER5 = A6;

float consigneFader5 = -1.0f;
bool consigneRecueFader5 = false;
bool demandeMoteurFader5 = false;
bool moteurFader5Actif = false;
bool synchroniserApresMoteurFader5 = false;
bool protectionMoteurBoutonFader5 = false;
bool repriseMoteurApresBoutonFader5 = false;
bool attenteMouvementManuelFader5 = false;
float referencePositionManuelleFader5 = 0.0f;
float derniereValeurManuelleEnvoyeeFader5 = -1.0f;
unsigned long dernierEnvoiManuelFader5 = 0;
unsigned long finProtectionMoteurFader5 = 0;
unsigned long dernierChangementConsigneFader5 = 0;
unsigned long dernierControleMoteurFader5 = 0;
float derniereValeurOSC_Fader5 = -1.0f;
const int ADC_MIN_FADER5 = 40;
const int ADC_MAX_FADER5 = 4060;

float consigneFader4 = -1.0f;
bool consigneRecueFader4 = false;
bool demandeMoteurFader4 = false;
bool moteurFader4Actif = false;
bool synchroniserApresMoteurFader4 = false;
bool protectionMoteurBoutonFader4 = false;
bool repriseMoteurApresBoutonFader4 = false;
bool attenteMouvementManuelFader4 = false;
float referencePositionManuelleFader4 = 0.0f;
float derniereValeurManuelleEnvoyeeFader4 = -1.0f;
unsigned long dernierEnvoiManuelFader4 = 0;
unsigned long finProtectionMoteurFader4 = 0;
unsigned long dernierChangementConsigneFader4 = 0;
unsigned long dernierControleMoteurFader4 = 0;
float derniereValeurOSC_Fader4 = -1.0f;
const int ADC_MIN_FADER4 = 40;
const int ADC_MAX_FADER4 = 4060;

float consigneFader3 = -1.0f;
bool consigneRecueFader3 = false;
bool demandeMoteurFader3 = false;
bool moteurFader3Actif = false;
bool synchroniserApresMoteurFader3 = false;
bool protectionMoteurBoutonFader3 = false;
bool repriseMoteurApresBoutonFader3 = false;
bool attenteMouvementManuelFader3 = false;
float referencePositionManuelleFader3 = 0.0f;
float derniereValeurManuelleEnvoyeeFader3 = -1.0f;
unsigned long dernierEnvoiManuelFader3 = 0;
unsigned long finProtectionMoteurFader3 = 0;
unsigned long dernierChangementConsigneFader3 = 0;
unsigned long dernierControleMoteurFader3 = 0;
float derniereValeurOSC_Fader3 = -1.0f;

const int ADC_MIN_FADER3 = 40;
const int ADC_MAX_FADER3 = 4060;

// Etats independants du moteur 2.
float consigneFader2 = -1.0f;
bool consigneRecueFader2 = false;
bool demandeMoteurFader2 = false;
bool moteurFader2Actif = false;
bool synchroniserApresMoteurFader2 = false;
bool protectionMoteurBoutonFader2 = false;
bool repriseMoteurApresBoutonFader2 = false;
bool attenteMouvementManuelFader2 = false;
float referencePositionManuelleFader2 = 0.0f;
float derniereValeurManuelleEnvoyeeFader2 = -1.0f;
unsigned long dernierEnvoiManuelFader2 = 0;
unsigned long finProtectionMoteurFader2 = 0;
unsigned long dernierChangementConsigneFader2 = 0;
unsigned long dernierControleMoteurFader2 = 0;
float derniereValeurOSC_Fader2 = -1.0f;

const int ADC_MIN_FADER2 = 40;
const int ADC_MAX_FADER2 = 4060;

const int ADC_MIN_FADER1 = 40;
const int ADC_MAX_FADER1 = 4060;
const float ZONE_ARRET_MOTEUR = 1.0f;       // Pourcentage
const int PWM_LENT_MOTEUR = 64;
const int PWM_RAPIDE_MOTEUR = 85;
const float SEUIL_ACTIVATION_MOTEUR = 0.8f;
const float SEUIL_MOUVEMENT_MANUEL = 1.5f;

float consigneFader1 = -1.0f;
bool consigneRecueFader1 = false;
bool demandeMoteurFader1 = false;
bool moteurFader1Actif = false;
bool synchroniserApresMoteur = false;
unsigned long dernierControleMoteur = 0;

bool protectionMoteurBoutonFader1 = false;
unsigned long finProtectionMoteurFader1 = 0;
const unsigned long DELAI_PROTECTION_BOUTON = 700;
const unsigned long DELAI_STABILITE_EOS = 250;
unsigned long dernierChangementConsigneFader1 = 0;
float derniereValeurOSC_Fader1 = -1.0f;
bool repriseMoteurApresBouton = false;
bool attenteMouvementManuelFader1 = false;
float referencePositionManuelleFader1 = 0.0f;
float derniereValeurManuelleEnvoyee = -1.0f;
unsigned long dernierEnvoiManuelFader1 = 0;
const unsigned long DELAI_RETOUR_OSC_EOS = 3500;

int lirePotentiometreFader1() {
  long somme = 0;
  for (int i = 0; i < 4; i++) {
    somme += analogRead(PIN_POTENTIOMETRE_FADER1);
  }
  return (int)(somme / 4);
}

float lirePositionFader1() {
  int brut = lirePotentiometreFader1();
  float position = (brut - ADC_MIN_FADER1) * 100.0f /
                   (ADC_MAX_FADER1 - ADC_MIN_FADER1);
  return constrain(position, 0.0f, 100.0f);
}

void arreterMoteurFader1() {
  analogWrite(PIN_PWMA, 0);
  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, LOW);
  moteurFader1Actif = false;
  // STBY est commun : ne le couper que si le moteur 2 est egalement arrete.
  if (!moteurFader2Actif && !moteurFader3Actif && !moteurFader4Actif && !moteurFader5Actif) digitalWrite(PIN_STBY, LOW);
}

void initialiserMoteurFader1() {
  // Mettre le pont en veille avant toute autre configuration.
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);
  pinMode(PIN_PWMA, OUTPUT);
  analogWrite(PIN_PWMA, 0);
  pinMode(PIN_AIN1, OUTPUT);
  digitalWrite(PIN_AIN1, LOW);
  pinMode(PIN_AIN2, OUTPUT);
  digitalWrite(PIN_AIN2, LOW);
  Serial1.println("TB6612FNG pret - moteur maintenu a l'arret au demarrage.");
}

void commanderMoteurFader1() {
  if (protectionMoteurBoutonFader1) {
    arreterMoteurFader1();
    demandeMoteurFader1 = false;
    return;
  }

  if (!consigneRecueFader1 || !demandeMoteurFader1) {
    arreterMoteurFader1();
    return;
  }

  float position = lirePositionFader1();
  float erreur = consigneFader1 - position;

  if (fabsf(erreur) <= ZONE_ARRET_MOTEUR) {
    arreterMoteurFader1();
    demandeMoteurFader1 = false;
    synchroniserApresMoteur = true;
    return;
  }

  int pwm = (fabsf(erreur) > 5.0f) ? PWM_RAPIDE_MOTEUR : PWM_LENT_MOTEUR;

  if (erreur > 0.0f) {
    digitalWrite(PIN_AIN1, HIGH);
    digitalWrite(PIN_AIN2, LOW);
  } else {
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, HIGH);
  }

  digitalWrite(PIN_STBY, HIGH);
  analogWrite(PIN_PWMA, pwm);
  moteurFader1Actif = true;
}

void mettreAJourMoteurFader1() {
  if (millis() - dernierControleMoteur < 10) return;
  dernierControleMoteur = millis();
  commanderMoteurFader1();
}

// =====================================================
// PILOTAGE DU MOTEUR DU FADER 2
// =====================================================

int lirePotentiometreFader2() {
  long somme = 0;
  for (int i = 0; i < 4; i++) somme += analogRead(PIN_POTENTIOMETRE_FADER2);
  return (int)(somme / 4);
}

float lirePositionFader2() {
  int brut = lirePotentiometreFader2();
  float position = (brut - ADC_MIN_FADER2) * 100.0f /
                   (ADC_MAX_FADER2 - ADC_MIN_FADER2);
  return constrain(position, 0.0f, 100.0f);
}

void arreterMoteurFader2() {
  analogWrite(PIN_PWMB, 0);
  digitalWrite(PIN_BIN1, LOW);
  digitalWrite(PIN_BIN2, LOW);
  moteurFader2Actif = false;
  // Ne pas mettre le driver global en veille si le moteur 1 tourne encore.
  if (!moteurFader1Actif && !moteurFader3Actif && !moteurFader4Actif && !moteurFader5Actif) digitalWrite(PIN_STBY, LOW);
}

void initialiserMoteurFader2() {
  pinMode(PIN_PWMB, OUTPUT);
  analogWrite(PIN_PWMB, 0);
  pinMode(PIN_BIN1, OUTPUT);
  digitalWrite(PIN_BIN1, LOW);
  pinMode(PIN_BIN2, OUTPUT);
  digitalWrite(PIN_BIN2, LOW);
  arreterMoteurFader2();
  Serial1.println("Canal moteur 2 initialise (PWM 6, IN1 24, IN2 25).");
}

void commanderMoteurFader2() {
  if (protectionMoteurBoutonFader2 || !consigneRecueFader2 || !demandeMoteurFader2) {
    arreterMoteurFader2();
    if (protectionMoteurBoutonFader2) demandeMoteurFader2 = false;
    return;
  }

  float position = lirePositionFader2();
  float erreur = consigneFader2 - position;

  if (fabsf(erreur) <= ZONE_ARRET_MOTEUR) {
    arreterMoteurFader2();
    demandeMoteurFader2 = false;
    synchroniserApresMoteurFader2 = true;
    return;
  }

  int pwm = (fabsf(erreur) > 5.0f) ? PWM_RAPIDE_MOTEUR : PWM_LENT_MOTEUR;
  if (erreur > 0.0f) {
    digitalWrite(PIN_BIN1, HIGH);
    digitalWrite(PIN_BIN2, LOW);
  } else {
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, HIGH);
  }

  digitalWrite(PIN_STBY, HIGH);
  analogWrite(PIN_PWMB, pwm);
  moteurFader2Actif = true;
}

void mettreAJourMoteurFader2() {
  if (millis() - dernierControleMoteurFader2 < 10) return;
  dernierControleMoteurFader2 = millis();
  commanderMoteurFader2();
}

// =====================================================
// PILOTAGE DU MOTEUR DU FADER 3
// =====================================================

int lirePotentiometreFader3() {
  long somme = 0;
  for (int i = 0; i < 4; i++) somme += analogRead(PIN_POTENTIOMETRE_FADER3);
  return (int)(somme / 4);
}

float lirePositionFader3() {
  int brut = lirePotentiometreFader3();
  float position = (brut - ADC_MIN_FADER3) * 100.0f /
                   (ADC_MAX_FADER3 - ADC_MIN_FADER3);
  return constrain(position, 0.0f, 100.0f);
}

void arreterMoteurFader3() {
  analogWrite(PIN_PWMC, 0);
  digitalWrite(PIN_CIN1, LOW);
  digitalWrite(PIN_CIN2, LOW);
  moteurFader3Actif = false;
  // STBY est commun aux trois canaux : ne l'abaisser que si tous sont arretes.
  if (!moteurFader1Actif && !moteurFader2Actif && !moteurFader4Actif && !moteurFader5Actif) digitalWrite(PIN_STBY, LOW);
}

void initialiserMoteurFader3() {
  pinMode(PIN_PWMC, OUTPUT);
  analogWrite(PIN_PWMC, 0);
  pinMode(PIN_CIN1, OUTPUT);
  digitalWrite(PIN_CIN1, LOW);
  pinMode(PIN_CIN2, OUTPUT);
  digitalWrite(PIN_CIN2, LOW);
  arreterMoteurFader3();
  Serial1.println("Canal moteur 3 initialise (PWM 7, IN1 26, IN2 27).");
}

void commanderMoteurFader3() {
  if (protectionMoteurBoutonFader3 || !consigneRecueFader3 || !demandeMoteurFader3) {
    arreterMoteurFader3();
    if (protectionMoteurBoutonFader3) demandeMoteurFader3 = false;
    return;
  }

  float position = lirePositionFader3();
  float erreur = consigneFader3 - position;

  if (fabsf(erreur) <= ZONE_ARRET_MOTEUR) {
    arreterMoteurFader3();
    demandeMoteurFader3 = false;
    synchroniserApresMoteurFader3 = true;
    return;
  }

  int pwm = (fabsf(erreur) > 5.0f) ? PWM_RAPIDE_MOTEUR : PWM_LENT_MOTEUR;
  if (erreur > 0.0f) {
    digitalWrite(PIN_CIN1, HIGH);
    digitalWrite(PIN_CIN2, LOW);
  } else {
    digitalWrite(PIN_CIN1, LOW);
    digitalWrite(PIN_CIN2, HIGH);
  }

  digitalWrite(PIN_STBY, HIGH);
  analogWrite(PIN_PWMC, pwm);
  moteurFader3Actif = true;
}

void mettreAJourMoteurFader3() {
  if (millis() - dernierControleMoteurFader3 < 10) return;
  dernierControleMoteurFader3 = millis();
  commanderMoteurFader3();
}

// =====================================================
// PILOTAGE DU MOTEUR DU FADER 4
// =====================================================

int lirePotentiometreFader4() {
  long somme = 0;
  for (int i = 0; i < 4; i++) somme += analogRead(PIN_POTENTIOMETRE_FADER4);
  return (int)(somme / 4);
}

float lirePositionFader4() {
  int brut = lirePotentiometreFader4();
  float position = (brut - ADC_MIN_FADER4) * 100.0f /
                   (ADC_MAX_FADER4 - ADC_MIN_FADER4);
  return constrain(position, 0.0f, 100.0f);
}

void arreterMoteurFader4() {
  analogWrite(PIN_PWMD, 0);
  digitalWrite(PIN_DIN1, LOW);
  digitalWrite(PIN_DIN2, LOW);
  moteurFader4Actif = false;
  if (!moteurFader1Actif && !moteurFader2Actif && !moteurFader3Actif && !moteurFader5Actif) digitalWrite(PIN_STBY, LOW);
}

void initialiserMoteurFader4() {
  pinMode(PIN_PWMD, OUTPUT);
  analogWrite(PIN_PWMD, 0);
  pinMode(PIN_DIN1, OUTPUT);
  digitalWrite(PIN_DIN1, LOW);
  pinMode(PIN_DIN2, OUTPUT);
  digitalWrite(PIN_DIN2, LOW);
  arreterMoteurFader4();
  Serial1.println("Canal moteur 4 initialise (PWM 8, IN1 28, IN2 29). A3.");
}

void commanderMoteurFader4() {
  if (protectionMoteurBoutonFader4 || !consigneRecueFader4 || !demandeMoteurFader4) {
    arreterMoteurFader4();
    if (protectionMoteurBoutonFader4) demandeMoteurFader4 = false;
    return;
  }
  float position = lirePositionFader4();
  float erreur = consigneFader4 - position;
  if (fabsf(erreur) <= ZONE_ARRET_MOTEUR) {
    arreterMoteurFader4();
    demandeMoteurFader4 = false;
    synchroniserApresMoteurFader4 = true;
    return;
  }
  int pwm = (fabsf(erreur) > 5.0f) ? PWM_RAPIDE_MOTEUR : PWM_LENT_MOTEUR;
  if (erreur > 0.0f) {
    digitalWrite(PIN_DIN1, HIGH);
    digitalWrite(PIN_DIN2, LOW);
  } else {
    digitalWrite(PIN_DIN1, LOW);
    digitalWrite(PIN_DIN2, HIGH);
  }
  digitalWrite(PIN_STBY, HIGH);
  analogWrite(PIN_PWMD, pwm);
  moteurFader4Actif = true;
}

void mettreAJourMoteurFader4() {
  if (millis() - dernierControleMoteurFader4 < 10) return;
  dernierControleMoteurFader4 = millis();
  commanderMoteurFader4();
}

// =====================================================
// PILOTAGE DU MOTEUR DU FADER 5
// =====================================================

int lirePotentiometreFader5() {
  long somme = 0;
  for (int i = 0; i < 4; i++) somme += analogRead(PIN_POTENTIOMETRE_FADER5);
  return (int)(somme / 4);
}

float lirePositionFader5() {
  int brut = lirePotentiometreFader5();
  float position = (brut - ADC_MIN_FADER5) * 100.0f /
                   (ADC_MAX_FADER5 - ADC_MIN_FADER5);
  return constrain(position, 0.0f, 100.0f);
}

void arreterMoteurFader5() {
  analogWrite(PIN_PWME, 0);
  digitalWrite(PIN_EIN1, LOW);
  digitalWrite(PIN_EIN2, LOW);
  moteurFader5Actif = false;
  if (!moteurFader1Actif && !moteurFader2Actif && !moteurFader3Actif && !moteurFader4Actif && !moteurFader5Actif) {
    digitalWrite(PIN_STBY, LOW);
  }
}

void initialiserMoteurFader5() {
  pinMode(PIN_PWME, OUTPUT);
  analogWrite(PIN_PWME, 0);
  pinMode(PIN_EIN1, OUTPUT);
  digitalWrite(PIN_EIN1, LOW);
  pinMode(PIN_EIN2, OUTPUT);
  digitalWrite(PIN_EIN2, LOW);
  arreterMoteurFader5();
  Serial1.println("Canal moteur 5 initialise (PWM 9, IN1 30, IN2 31). A6.");
}

void commanderMoteurFader5() {
  if (protectionMoteurBoutonFader5 || !consigneRecueFader5 || !demandeMoteurFader5) {
    arreterMoteurFader5();
    if (protectionMoteurBoutonFader5) demandeMoteurFader5 = false;
    return;
  }

  float position = lirePositionFader5();
  float erreur = consigneFader5 - position;
  if (fabsf(erreur) <= ZONE_ARRET_MOTEUR) {
    arreterMoteurFader5();
    demandeMoteurFader5 = false;
    synchroniserApresMoteurFader5 = true;
    return;
  }

  int pwm = (fabsf(erreur) > 5.0f) ? PWM_RAPIDE_MOTEUR : PWM_LENT_MOTEUR;
  if (erreur > 0.0f) {
    digitalWrite(PIN_EIN1, HIGH);
    digitalWrite(PIN_EIN2, LOW);
  } else {
    digitalWrite(PIN_EIN1, LOW);
    digitalWrite(PIN_EIN2, HIGH);
  }
  digitalWrite(PIN_STBY, HIGH);
  analogWrite(PIN_PWME, pwm);
  moteurFader5Actif = true;
}

void mettreAJourMoteurFader5() {
  if (millis() - dernierControleMoteurFader5 < 10) return;
  dernierControleMoteurFader5 = millis();
  commanderMoteurFader5();
}

void reprendreSuiviMoteurApresBoutonFader5() {
  if (!repriseMoteurApresBoutonFader5 || protectionMoteurBoutonFader5) return;
  if (millis() - finProtectionMoteurFader5 < DELAI_PROTECTION_BOUTON) return;
  if (millis() - dernierChangementConsigneFader5 < DELAI_STABILITE_EOS) return;
  repriseMoteurApresBoutonFader5 = false;
  demandeMoteurFader5 = false;
}

void reprendreSuiviMoteurApresBoutonFader4() {
  if (!repriseMoteurApresBoutonFader4 || protectionMoteurBoutonFader4) return;
  if (millis() - finProtectionMoteurFader4 < DELAI_PROTECTION_BOUTON) return;
  if (millis() - dernierChangementConsigneFader4 < DELAI_STABILITE_EOS) return;
  repriseMoteurApresBoutonFader4 = false;
  demandeMoteurFader4 = false;
}

void reprendreSuiviMoteurApresBoutonFader3() {
  if (!repriseMoteurApresBoutonFader3 || protectionMoteurBoutonFader3) return;
  if (millis() - finProtectionMoteurFader3 < DELAI_PROTECTION_BOUTON) return;
  if (millis() - dernierChangementConsigneFader3 < DELAI_STABILITE_EOS) return;
  repriseMoteurApresBoutonFader3 = false;
  demandeMoteurFader3 = false;
}

void reprendreSuiviMoteurApresBoutonFader2() {
  if (!repriseMoteurApresBoutonFader2 || protectionMoteurBoutonFader2) return;
  if (millis() - finProtectionMoteurFader2 < DELAI_PROTECTION_BOUTON) return;
  if (millis() - dernierChangementConsigneFader2 < DELAI_STABILITE_EOS) return;
  repriseMoteurApresBoutonFader2 = false;
  demandeMoteurFader2 = false;
}

void reprendreSuiviMoteurApresBouton() {
  if (!repriseMoteurApresBouton || protectionMoteurBoutonFader1) return;
  if (millis() - finProtectionMoteurFader1 < DELAI_PROTECTION_BOUTON) return;
  if (millis() - dernierChangementConsigneFader1 < DELAI_STABILITE_EOS) return;

  repriseMoteurApresBouton = false;
  demandeMoteurFader1 = false;
  // Apres FIRE/STOP, le moteur attend une nouvelle consigne EOS.
}

// =====================================================
// GESTION DES PAGES OSC
// =====================================================

uint8_t pagesDisponibles[MAX_PAGES_OSC];

uint8_t nombrePagesDisponibles = 0;
uint8_t indexPageCourante = 0;
uint8_t pageOSCCourante = 1;

bool balayageTermine = false;
bool affichageSuspenduPendantScan = false;

// =====================================================
// BROCHAGE DES 15 BOUTONS
// =====================================================

const uint8_t brochesBoutons[NOMBRE_BOUTONS] = {
  11, 12, 10,
  21, 13, 22,
  23, 32, 39,
  41, 33, 38,
  40, 34, 37
};

// =====================================================
// COMMANDES OSC DES 15 BOUTONS
// =====================================================

const char* commandesBoutons[NOMBRE_BOUTONS] = {

  // FADER 1
  "/eos/fader/1/1/fire",
  "/eos/fader/1/1/load",
  "/eos/fader/1/1/stop",

  // FADER 2
  "/eos/fader/1/2/fire",
  "/eos/fader/1/2/load",
  "/eos/fader/1/2/stop",

  // FADER 3
  "/eos/fader/1/3/fire",
  "/eos/fader/1/3/load",
  "/eos/fader/1/3/stop",

  // FADER 4
  "/eos/fader/1/4/fire",
  "/eos/fader/1/4/load",
  "/eos/fader/1/4/stop",

  // FADER 5
  "/eos/fader/1/5/fire",
  "/eos/fader/1/5/load",
  "/eos/fader/1/5/stop"
};

// =====================================================
// ANTI-REBOND DES 15 BOUTONS
// =====================================================

bool etatStable[NOMBRE_BOUTONS];
bool derniereLecture[NOMBRE_BOUTONS];

unsigned long dernierChangement[NOMBRE_BOUTONS];

const unsigned long TEMPS_ANTIREBOND = 30;

// =====================================================
// BOUTONS DE NAVIGATION
// =====================================================

const uint8_t PIN_PAGE_PREV = 35;
const uint8_t PIN_PAGE_NEXT = 36;

bool etatPagePrev = HIGH;
bool lecturePagePrev = HIGH;
unsigned long tempsPagePrev = 0;

bool etatPageNext = HIGH;
bool lecturePageNext = HIGH;
unsigned long tempsPageNext = 0;

const unsigned long TEMPS_MAINTIEN_SCAN = 3000;

unsigned long debutCombinaisonPages = 0;

bool combinaisonPagesActive = false;
bool combinaisonVerrouillee = false;
bool balayageDeclenche = false;

bool appuiPrevEnAttente = false;
bool appuiNextEnAttente = false;

// =====================================================
// CONSTRUCTION ET ENVOI DES PAQUETS OSC (UDP ou USB/SLIP)
// =====================================================
uint8_t paquetOSCTx[256];
size_t longueurOSCTx = 0;

void ecrireChaineOSC(const char* texte) {
  size_t longueur = strlen(texte) + 1;
  if (longueurOSCTx + longueur + 3 > sizeof(paquetOSCTx)) return;
  memcpy(paquetOSCTx + longueurOSCTx, texte, longueur);
  longueurOSCTx += longueur;
  while (longueurOSCTx % 4 != 0) paquetOSCTx[longueurOSCTx++] = 0;
}

void envoyerOSC(const char* adresse) {
  longueurOSCTx = 0;
  ecrireChaineOSC(adresse);
  ecrireChaineOSC(",");
  envoyerPaquetOSC(paquetOSCTx, longueurOSCTx);
}

void envoyerOSCFloat(const char* adresse, float valeur) {
  longueurOSCTx = 0;
  ecrireChaineOSC(adresse);
  ecrireChaineOSC(",f");
  if (longueurOSCTx + 4 > sizeof(paquetOSCTx)) return;
  uint32_t bits;
  memcpy(&bits, &valeur, sizeof(bits));
  paquetOSCTx[longueurOSCTx++] = (uint8_t)(bits >> 24);
  paquetOSCTx[longueurOSCTx++] = (uint8_t)(bits >> 16);
  paquetOSCTx[longueurOSCTx++] = (uint8_t)(bits >> 8);
  paquetOSCTx[longueurOSCTx++] = (uint8_t)bits;
  envoyerPaquetOSC(paquetOSCTx, longueurOSCTx);
}

// =====================================================
// SELECTION DIRECTE D'UNE PAGE OSC
// =====================================================

void selectionnerPageOSC(uint8_t page) {

  if (page < 1 || page > MAX_PAGES_OSC) return;

  char adresse[64];

  snprintf(
    adresse,
    sizeof(adresse),
    "/eos/fader/1/config/%u/5",
    page
  );

  Serial1.print("Selection page OSC : ");
  Serial1.println(page);

  envoyerOSC(adresse);

  pageOSCCourante = page;
}

// =====================================================
// INITIALISATION DES BOUTONS
// =====================================================

void initialiserBoutons() {

  Serial1.println("Initialisation des 15 boutons...");

  for (int i = 0; i < NOMBRE_BOUTONS; i++) {

    pinMode(brochesBoutons[i], INPUT_PULLUP);

    bool lecture = digitalRead(brochesBoutons[i]);

    etatStable[i] = lecture;
    derniereLecture[i] = lecture;

    dernierChangement[i] = millis();
  }

  pinMode(PIN_PAGE_PREV, INPUT_PULLUP);
  pinMode(PIN_PAGE_NEXT, INPUT_PULLUP);

  etatPagePrev = digitalRead(PIN_PAGE_PREV);
  lecturePagePrev = etatPagePrev;

  etatPageNext = digitalRead(PIN_PAGE_NEXT);
  lecturePageNext = etatPageNext;

  tempsPagePrev = millis();
  tempsPageNext = millis();

  Serial1.println("Boutons initialises.");
}

// =====================================================
// INITIALISATION DES FADERS ANALOGIQUES
// =====================================================

void initialiserFaders() {

  Serial1.println("Initialisation des 5 faders...");

  analogReadResolution(12);

  for (int i = 0; i < NOMBRE_FADERS; i++) {

    pinMode(brochesFaders[i], INPUT);

    long somme = 0;

    for (int j = 0; j < NOMBRE_LECTURES_FADER; j++) {
      somme += analogRead(brochesFaders[i]);
    }

    valeursBrutesFaders[i] =
      somme / NOMBRE_LECTURES_FADER;

    int valeurCalibree = constrain(valeursBrutesFaders[i], 40, 4060);

valeursEnvoyeesFaders[i] =
  (float)(valeurCalibree - 40) / (4060 - 40);

  }

  Serial1.println("Faders initialises.");
}

// =====================================================
// LECTURE FILTREE DES 5 FADERS
// =====================================================

void lireFaders() {

  if (millis() - derniereLectureFaders < INTERVALLE_LECTURE_FADERS) {
    return;
  }

  derniereLectureFaders = millis();

  for (int i = 0; i < NOMBRE_FADERS; i++) {
    long somme = 0;
    for (int j = 0; j < NOMBRE_LECTURES_FADER; j++) {
      somme += analogRead(brochesFaders[i]);
    }

    int lectureMoyenne = somme / NOMBRE_LECTURES_FADER;
    valeursBrutesFaders[i] = lectureMoyenne;

    // Afficher le pourcentage issu du potentiometre physique, sans attendre EOS.
    int adcOLED = constrain(lectureMoyenne, 40, 4060);
    int pourcentageOLED = (int)lroundf(((float)(adcOLED - 40) / 4020.0f) * 100.0f);
    pourcentageOLED = constrain(pourcentageOLED, 0, 100);

    if (pourcentageOLED != dernierPourcentageOLED[i]) {
      dernierPourcentageOLED[i] = pourcentageOLED;
      // Marquer l'OLED comme a actualiser, sans faire d'I2C pendant la lecture ADC.
      oledFaderAActualiser[i] = true;
    }

    int valeurCalibree = constrain(lectureMoyenne, 40, 4060);

float valeur =
  (float)(valeurCalibree - 40) / (4060 - 40);

valeur = constrain(valeur, 0.0f, 1.0f);

    // Fader 1 : ne jamais renvoyer a EOS la position produite par le moteur.
    if (i == 0) {
      float position = lirePositionFader1();

      if (synchroniserApresMoteur) {
        valeursEnvoyeesFaders[0] = constrain(position / 100.0f, 0.0f, 1.0f);
        referencePositionManuelleFader1 = position;
        attenteMouvementManuelFader1 = true;
        synchroniserApresMoteur = false;
      }

      if (moteurFader1Actif || demandeMoteurFader1) {
        continue;
      }

      // Apres une consigne EOS, attendre un mouvement manuel volontaire.
      if (attenteMouvementManuelFader1) {
        if (fabsf(position - referencePositionManuelleFader1) < SEUIL_MOUVEMENT_MANUEL) {
          continue;
        }
        attenteMouvementManuelFader1 = false;
      }
    }

    // Fader 2 : ne pas renvoyer a EOS la position produite par son moteur.
    if (i == 1) {
      float position2 = lirePositionFader2();
      if (synchroniserApresMoteurFader2) {
        valeursEnvoyeesFaders[1] = constrain(position2 / 100.0f, 0.0f, 1.0f);
        referencePositionManuelleFader2 = position2;
        attenteMouvementManuelFader2 = true;
        synchroniserApresMoteurFader2 = false;
      }
      if (moteurFader2Actif || demandeMoteurFader2) continue;
      if (attenteMouvementManuelFader2) {
        if (fabsf(position2 - referencePositionManuelleFader2) < SEUIL_MOUVEMENT_MANUEL) continue;
        attenteMouvementManuelFader2 = false;
      }
    }

    // Fader 3 : ignorer le mouvement genere par le moteur et resynchroniser a l'arret.
    if (i == 2) {
      float position3 = lirePositionFader3();
      if (synchroniserApresMoteurFader3) {
        valeursEnvoyeesFaders[2] = constrain(position3 / 100.0f, 0.0f, 1.0f);
        referencePositionManuelleFader3 = position3;
        attenteMouvementManuelFader3 = true;
        synchroniserApresMoteurFader3 = false;
      }
      if (moteurFader3Actif || demandeMoteurFader3) continue;
      if (attenteMouvementManuelFader3) {
        if (fabsf(position3 - referencePositionManuelleFader3) < SEUIL_MOUVEMENT_MANUEL) continue;
        attenteMouvementManuelFader3 = false;
      }
    }

    // Fader 4 : ignorer le mouvement genere par le moteur et resynchroniser a l'arret.
    if (i == 3) {
      float position4 = lirePositionFader4();
      if (synchroniserApresMoteurFader4) {
        valeursEnvoyeesFaders[3] = constrain(position4 / 100.0f, 0.0f, 1.0f);
        referencePositionManuelleFader4 = position4;
        attenteMouvementManuelFader4 = true;
        synchroniserApresMoteurFader4 = false;
      }
      if (moteurFader4Actif || demandeMoteurFader4) continue;
      if (attenteMouvementManuelFader4) {
        if (fabsf(position4 - referencePositionManuelleFader4) < SEUIL_MOUVEMENT_MANUEL) continue;
        attenteMouvementManuelFader4 = false;
      }
    }

    // Fader 5 : ignorer le mouvement genere par le moteur et resynchroniser a l'arret.
    if (i == 4) {
      float position5 = lirePositionFader5();
      if (synchroniserApresMoteurFader5) {
        valeursEnvoyeesFaders[4] = constrain(position5 / 100.0f, 0.0f, 1.0f);
        referencePositionManuelleFader5 = position5;
        attenteMouvementManuelFader5 = true;
        synchroniserApresMoteurFader5 = false;
      }
      if (moteurFader5Actif || demandeMoteurFader5) continue;
      if (attenteMouvementManuelFader5) {
        if (fabsf(position5 - referencePositionManuelleFader5) < SEUIL_MOUVEMENT_MANUEL) continue;
        attenteMouvementManuelFader5 = false;
      }
    }

    if (fabsf(valeur - valeursEnvoyeesFaders[i]) >= DEADBAND_FADER) {
      char adresse[64];
      snprintf(adresse, sizeof(adresse), "/eos/fader/1/%d", i + 1);
      envoyerOSCFloat(adresse, valeur);
      valeursEnvoyeesFaders[i] = valeur;

      if (i == 0) {
        derniereValeurManuelleEnvoyee = valeur;
        dernierEnvoiManuelFader1 = millis();
      }
      if (i == 1) {
        derniereValeurManuelleEnvoyeeFader2 = valeur;
        dernierEnvoiManuelFader2 = millis();
      }
      if (i == 4) {
        derniereValeurManuelleEnvoyeeFader5 = valeur;
        dernierEnvoiManuelFader5 = millis();
      }
    }
  }

}

// =====================================================
// GESTION DES 15 BOUTONS
// =====================================================

void lireBoutons() {

  for (int i = 0; i < NOMBRE_BOUTONS; i++) {

    bool lecture = digitalRead(brochesBoutons[i]);

    if (lecture != derniereLecture[i]) {

      derniereLecture[i] = lecture;
      dernierChangement[i] = millis();
    }

    if (
      millis() - dernierChangement[i] >=
      TEMPS_ANTIREBOND
    ) {

      if (lecture != etatStable[i]) {

        etatStable[i] = lecture;

        // Protection moteur du fader 1 pendant FIRE et STOP.
        // Fader 1 : FIRE = index 0, LOAD = 1, STOP = 2.
        if (i == 0 || i == 2) {
          if (etatStable[i] == LOW) {
            protectionMoteurBoutonFader1 = true;
            arreterMoteurFader1();
            demandeMoteurFader1 = false;
            synchroniserApresMoteur = false;
          } else {
            protectionMoteurBoutonFader1 = false;
            finProtectionMoteurFader1 = millis();
            dernierChangementConsigneFader1 = millis();
            repriseMoteurApresBouton = true;
          }
        }
        // Fader 2 : FIRE (index 3) et STOP (index 5) protegent le moteur 2.
        if (i == 3 || i == 5) {
          if (etatStable[i] == LOW) {
            protectionMoteurBoutonFader2 = true;
            arreterMoteurFader2();
            demandeMoteurFader2 = false;
            synchroniserApresMoteurFader2 = false;
          } else {
            protectionMoteurBoutonFader2 = false;
            finProtectionMoteurFader2 = millis();
            dernierChangementConsigneFader2 = millis();
            repriseMoteurApresBoutonFader2 = true;
          }
        }

        // Fader 3 : FIRE (index 6) et STOP (index 8) protegent le moteur 3.
        if (i == 6 || i == 8) {
          if (etatStable[i] == LOW) {
            protectionMoteurBoutonFader3 = true;
            arreterMoteurFader3();
            demandeMoteurFader3 = false;
            synchroniserApresMoteurFader3 = false;
          } else {
            protectionMoteurBoutonFader3 = false;
            finProtectionMoteurFader3 = millis();
            dernierChangementConsigneFader3 = millis();
            repriseMoteurApresBoutonFader3 = true;
          }
        }

        // Fader 4 : FIRE (index 9) et STOP (index 11) protegent le moteur 4.
        if (i == 9 || i == 11) {
          if (etatStable[i] == LOW) {
            protectionMoteurBoutonFader4 = true;
            arreterMoteurFader4();
            demandeMoteurFader4 = false;
            synchroniserApresMoteurFader4 = false;
          } else {
            protectionMoteurBoutonFader4 = false;
            finProtectionMoteurFader4 = millis();
            dernierChangementConsigneFader4 = millis();
            repriseMoteurApresBoutonFader4 = true;
          }
        }

        // Fader 5 : FIRE (index 12) et STOP (index 14) protegent le moteur 5.
        if (i == 12 || i == 14) {
          if (etatStable[i] == LOW) {
            protectionMoteurBoutonFader5 = true;
            arreterMoteurFader5();
            demandeMoteurFader5 = false;
            synchroniserApresMoteurFader5 = false;
          } else {
            protectionMoteurBoutonFader5 = false;
            finProtectionMoteurFader5 = millis();
            dernierChangementConsigneFader5 = millis();
            repriseMoteurApresBoutonFader5 = true;
          }
        }

        int numeroFader = (i / 3) + 1;
        int typeBouton = i % 3;

        // FIRE : envoi 1 a l'appui, 0 au relachement
        if (typeBouton == 0) {

          float valeur =
            (etatStable[i] == LOW) ? 1.0 : 0.0;

          envoyerOSCFloat(
            commandesBoutons[i],
            valeur
          );

        }

        // LOAD et STOP : envoi uniquement a l'appui
        else if (etatStable[i] == LOW) {

          envoyerOSC(commandesBoutons[i]);
        }
      }
    }
  }
}

// =====================================================
// Informations OSC dans la bande jaune des OLED pendant
// le balayage et l'attente/perte de liaison reseau.
// OLED 2 : port UDP d'ecoute du FaderWing (OSC RX).
// OLED 3 : masque reseau.
// OLED 4 : adresse IP du FaderWing.
// OLED 5 : port UDP de destination vers EOS (OSC TX).
// =====================================================
void afficherEnteteReseauOLED(uint8_t canal) {
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 3);

  if (canal == 1) {
    display.print("OSC RX : ");
    display.print(PORT_TEENSY);
  } else if (canal == 2) {
    display.print("MASK ");
    display.print(subnet[0]); display.print(".");
    display.print(subnet[1]); display.print(".");
    display.print(subnet[2]); display.print(".");
    display.print(subnet[3]);
  } else if (canal == 3) {
    display.print("IP ");
    display.print(ip[0]); display.print(".");
    display.print(ip[1]); display.print(".");
    display.print(ip[2]); display.print(".");
    display.print(ip[3]);
  } else if (canal == 4) {
    display.print("OSC TX : ");
    display.print(PORT_EOS);
  }
}

// AFFICHAGE DES 5 OLED PENDANT LE BALAYAGE EOS
// OLED 1 et 5 : identite FaderWing
// OLED 2, 3 et 4 : message DETECTION / DES / FADER
// =====================================================

void afficherOLEDsBalayage() {

  // OLED 1 : FADERWING 5 / MAX ELLUL
  if (ecranOK[0]) {
    selectionnerCanal(0);
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(31, 18);
    display.print("FADERWING 5");
    display.setCursor(37, 36);
    display.print("MAX ELLUL");
    display.display();
  }

  // OLED 2 : DETECTION
  if (ecranOK[1]) {
    selectionnerCanal(1);
    display.clearDisplay();
    afficherEnteteReseauOLED(1);
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(2);
    display.setCursor(10, 31);
    display.print("DETECTION");
    display.display();
  }

  // OLED 3 : DES
  if (ecranOK[2]) {
    selectionnerCanal(2);
    display.clearDisplay();
    afficherEnteteReseauOLED(2);
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(2);
    display.setCursor(46, 31);
    display.print("DES");
    display.display();
  }

  // OLED 4 : FADER
  if (ecranOK[3]) {
    selectionnerCanal(3);
    display.clearDisplay();
    afficherEnteteReseauOLED(3);
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(2);
    display.setCursor(34, 31);
    display.print("FADER");
    display.display();
  }

  // OLED 5 : OSC TX dans la bande jaune + identite FaderWing
  if (ecranOK[4]) {
    selectionnerCanal(4);
    display.clearDisplay();
    afficherEnteteReseauOLED(4);
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(31, 18);
    display.print("FADERWING 5");
    display.setCursor(37, 36);
    display.print("MAX ELLUL");
    display.display();
  }
}

// =====================================================
// ECRANS D'ATTENTE RESEAU (DEMARRAGE / PERTE RJ45)
// OLED 1 et 6 : identite FaderWing
// OLED 2 a 5 : ATTENTE / RESEAU / VERIFIEZ / CONNEXION
// =====================================================

void afficherAttenteReseau() {

  // OLED 1 : identite
  if (ecranOK[0]) {
    selectionnerCanal(0);
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(31, 18);
    display.print("FADERWING 5");
    display.setCursor(37, 36);
    display.print("MAX ELLUL");
    display.display();
  }

  const char* messages[4] = {"ATTENTE", "EOS OSC", "USB / ETH", "CONNEXION"};
  for (uint8_t i = 0; i < 4; i++) {
    uint8_t canal = i + 1;
    if (!ecranOK[canal]) continue;
    selectionnerCanal(canal);
    display.clearDisplay();
    if (canal >= 1 && canal <= 4) {
      afficherEnteteReseauOLED(canal);
    }
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(2);
    int largeur = strlen(messages[i]) * 12;
    int x = (128 - largeur) / 2;
    if (x < 0) x = 0;
    display.setCursor(x, 31);
    display.print(messages[i]);
    display.display();
  }

  // OLED 6 : identite (pas l'affichage de page tant que le RJ45 est absent)
  if (ecranOK[5]) {
    selectionnerCanal(5);
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(31, 18);
    display.print("FADERWING 5");
    display.setCursor(37, 36);
    display.print("MAX ELLUL");
    display.display();
  }
}

// =====================================================
// AFFICHAGE OLED FADER
// =====================================================

void afficherOLED(uint8_t index) {

  if (index >= NOMBRE_FADERS) return;
  if (!ecranOK[index]) return;
  if (affichageSuspenduPendantScan) return;

  selectionnerCanal(index);

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(1);
  display.setCursor(0, 2);

  display.print("1/");
  display.print(index + 1);

  char type[16] = "";
  char numero[8] = "";

  sscanf(noms[index], "%15s %7s", type, numero);

  display.setCursor(51, 2);
  display.print(type);
  display.print(numero);

  display.setCursor(98, 2);

  int adcAffiche = constrain(valeursBrutesFaders[index], 40, 4060);
  int pourcentagePhysique = (int)lroundf(((float)(adcAffiche - 40) / 4020.0f) * 100.0f);
  pourcentagePhysique = constrain(pourcentagePhysique, 0, 100);

  display.print(pourcentagePhysique);
  display.print("%");

  display.drawLine(0, 14, 127, 14, SSD1306_WHITE);

  char nom[64] = "";

  const char* premierEspace = strchr(noms[index], ' ');

  if (premierEspace != NULL) {

    const char* deuxiemeEspace =
      strchr(premierEspace + 1, ' ');

    if (deuxiemeEspace != NULL) {

      strncpy(
        nom,
        deuxiemeEspace + 1,
        sizeof(nom) - 1
      );

      nom[sizeof(nom) - 1] = '\0';
    }
  }

  if (strlen(nom) == 0) {
    strcpy(nom, "En attente");
  }

  int longueur = strlen(nom);
  int tailleTexte = longueur > 10 ? 1 : 2;

  int largeurTexte = longueur * 6 * tailleTexte;
  int x = (128 - largeurTexte) / 2;

  if (x < 0) x = 0;

  display.setTextSize(tailleTexte);
  display.setCursor(x, 31);
  display.print(nom);

  display.display();
}

// =====================================================
// CALCUL NOMENCLATURE PHYSIQUE EOS
// =====================================================

uint8_t pagePhysiqueEOS(uint8_t pageOSC) {

  return ((pageOSC - 1) / 2) + 1;
}

uint8_t sousPageEOS(uint8_t pageOSC) {

  return ((pageOSC - 1) % 2) + 1;
}

// =====================================================
// AFFICHAGE DU 6E OLED
// =====================================================

void afficherOLEDPage() {

  if (!ecranOK[5]) return;

  selectionnerCanal(5);

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(1);
  display.setCursor(2, 2);
  display.print("FaderWing 5 Max E");

  display.drawLine(0, 14, 127, 14, SSD1306_WHITE);

  if (!balayageTermine) {

    display.setTextSize(1);
    display.setCursor(10, 29);
    display.print("Detection des");

    display.setCursor(25, 43);
    display.print("fader EOS");

  }

  else if (nombrePagesDisponibles == 0) {

    display.setTextSize(1);
    display.setCursor(13, 27);
    display.print("Aucune page");

    display.setCursor(20, 40);
    display.print("configuree");

  }

  else {

    uint8_t pagePhysique =
      pagePhysiqueEOS(pageOSCCourante);

    uint8_t sousPage =
      sousPageEOS(pageOSCCourante);

    char ligne1[24];
    char ligne2[24];

    snprintf(
      ligne1,
      sizeof(ligne1),
      "OSC %u",
      pageOSCCourante
    );

    snprintf(
      ligne2,
      sizeof(ligne2),
      "Fader %u.%u",
      pagePhysique,
      sousPage
    );

    display.setTextSize(2);

    int largeur1 = strlen(ligne1) * 12;
    int x1 = (128 - largeur1) / 2;

    display.setCursor(x1, 20);
    display.print(ligne1);

    int largeur2 = strlen(ligne2) * 12;
    int x2 = (128 - largeur2) / 2;

    display.setCursor(x2, 40);
    display.print(ligne2);
  }

  display.display();
}

// =====================================================
// AFFICHAGE DES 6 OLED
// =====================================================

void afficherTousLesOLED() {

  for (int i = 0; i < NOMBRE_FADERS; i++) {
    afficherOLED(i);
  }

  afficherOLEDPage();
}

// Actualisation OLED differee : une seule ecriture I2C par intervalle,
// apres les traitements moteurs dans loop(), pour ne pas perturber leur cadence.
void actualiserOLEDPhysiques() {
  static unsigned long derniereActualisation = 0;
  static uint8_t prochainOLED = 0;

  if (affichageSuspenduPendantScan) return;
  if (millis() - derniereActualisation < 20) return;

  for (uint8_t n = 0; n < NOMBRE_FADERS; n++) {
    uint8_t i = (prochainOLED + n) % NOMBRE_FADERS;
    if (oledFaderAActualiser[i]) {
      oledFaderAActualiser[i] = false;
      prochainOLED = (i + 1) % NOMBRE_FADERS;
      derniereActualisation = millis();
      afficherOLED(i);
      return;
    }
  }
}

// =====================================================
// INITIALISATION DES OLED
// =====================================================

void initialiserOLEDs() {

  Serial1.println("Initialisation des six OLED...");

  for (int i = 0; i < NOMBRE_OLED; i++) {

    selectionnerCanal(i);
    delay(20);

    if (display.begin(
      SSD1306_SWITCHCAPVCC,
      ADRESSE_OLED
    )) {

      ecranOK[i] = true;

      Serial1.print("OLED ");
      Serial1.print(i + 1);
      Serial1.println(" : OK");

    } else {

      ecranOK[i] = false;

      Serial1.print("OLED ");
      Serial1.print(i + 1);
      Serial1.println(" : NON DETECTE");
    }
  }
}

// =====================================================
// LECTURE CHAINE OSC SECURISEE
// =====================================================

bool lireChaineOSC(
  byte* paquet,
  int taille,
  int& position,
  char* destination,
  int capacite
) {

  if (position < 0 || position >= taille) return false;

  int debut = position;

  while (position < taille && paquet[position] != 0) {
    position++;
  }

  if (position >= taille) return false;

  int longueur = position - debut;

  if (longueur >= capacite) return false;

  memcpy(destination, paquet + debut, longueur);
  destination[longueur] = '\0';

  position++;

  while (position % 4 != 0) {

    if (position >= taille) return false;

    position++;
  }

  return position <= taille;
}

// =====================================================
// DECODAGE DES MESSAGES OSC
// =====================================================

void traiterMessageOSC(byte* paquet, int taille) {

  int position = 0;

  char adresse[100];
  char types[30];

  if (!lireChaineOSC(
    paquet, taille, position,
    adresse, sizeof(adresse)
  )) return;

  if (!lireChaineOSC(
    paquet, taille, position,
    types, sizeof(types)
  )) return;

  int numeroFader = 0;
  char reste = '\0';

  // ---------------------------------
  // RECEPTION DES NOMS DE FADERS
  // ---------------------------------

  int resultatNom = sscanf(
    adresse,
    "/eos/out/fader/1/%d%c",
    &numeroFader,
    &reste
  );

  if (
    resultatNom >= 1 &&
    numeroFader >= 1 &&
    numeroFader <= NOMBRE_FADERS &&
    strcmp(types, ",s") == 0
  ) {

    char texte[64];

    if (lireChaineOSC(
      paquet, taille, position,
      texte, sizeof(texte)
    )) {

      if (strlen(texte) > 0) {

        strncpy(
          noms[numeroFader - 1],
          texte,
          sizeof(noms[0]) - 1
        );

        noms[numeroFader - 1][63] = '\0';

        if (!affichageSuspenduPendantScan) {
          afficherOLED(numeroFader - 1);
        }
      }
    }

    return;
  }

  // ---------------------------------
  // RECEPTION DES NIVEAUX
  // ---------------------------------

  int resultatNiveau = sscanf(
    adresse,
    "/eos/fader/1/%d%c",
    &numeroFader,
    &reste
  );

  if (
    resultatNiveau != 1 ||
    numeroFader < 1 ||
    numeroFader > NOMBRE_FADERS
  ) return;

  if (strcmp(types, ",f") != 0) return;

  if (position + 4 > taille) return;

  uint32_t bits =
    ((uint32_t)paquet[position] << 24) |
    ((uint32_t)paquet[position + 1] << 16) |
    ((uint32_t)paquet[position + 2] << 8) |
    ((uint32_t)paquet[position + 3]);

  float valeur;

  memcpy(&valeur, &bits, sizeof(valeur));

  if (!isfinite(valeur)) return;
  if (valeur < 0.0 || valeur > 1.0) return;

  niveaux[numeroFader - 1] = valeur;

  // Seul le moteur du fader 1 suit les consignes OSC recues d'EOS.
  if (numeroFader == 1 && balayageTermine) {
    float nouvelleConsigne = valeur * 100.0f;

    if (derniereValeurOSC_Fader1 < 0.0f ||
        fabsf(nouvelleConsigne - derniereValeurOSC_Fader1) > 0.2f) {
      derniereValeurOSC_Fader1 = nouvelleConsigne;
      dernierChangementConsigneFader1 = millis();
    }

    consigneFader1 = nouvelleConsigne;
    consigneRecueFader1 = true;

    if (protectionMoteurBoutonFader1 || repriseMoteurApresBouton ||
        (finProtectionMoteurFader1 != 0 &&
         millis() - finProtectionMoteurFader1 < DELAI_PROTECTION_BOUTON)) {
      // Memoriser la consigne mais ne pas redemarrer apres FIRE/STOP.
    } else {
      float positionPhysique = lirePositionFader1();
      float ecart = consigneFader1 - positionPhysique;

      bool echoCommandeManuelle =
        (millis() - dernierEnvoiManuelFader1 < DELAI_RETOUR_OSC_EOS) &&
        (derniereValeurManuelleEnvoyee >= 0.0f) &&
        (fabsf(valeur - derniereValeurManuelleEnvoyee) < 0.01f) &&
        (fabsf(ecart) <= SEUIL_ACTIVATION_MOTEUR);

      if (echoCommandeManuelle) {
        demandeMoteurFader1 = false;
      } else {
        demandeMoteurFader1 = (fabsf(ecart) > SEUIL_ACTIVATION_MOTEUR);
        referencePositionManuelleFader1 = positionPhysique;
        valeursEnvoyeesFaders[0] = positionPhysique / 100.0f;
        attenteMouvementManuelFader1 = true;
        synchroniserApresMoteur = false;
      }

      if (!demandeMoteurFader1 && moteurFader1Actif) {
        arreterMoteurFader1();
        synchroniserApresMoteur = true;
      }
    }
  }

  // Le moteur 2 suit uniquement les retours OSC du fader 2.
  if (numeroFader == 2 && balayageTermine) {
    float nouvelleConsigne = valeur * 100.0f;

    if (derniereValeurOSC_Fader2 < 0.0f ||
        fabsf(nouvelleConsigne - derniereValeurOSC_Fader2) > 0.2f) {
      derniereValeurOSC_Fader2 = nouvelleConsigne;
      dernierChangementConsigneFader2 = millis();
    }

    consigneFader2 = nouvelleConsigne;
    consigneRecueFader2 = true;

    if (protectionMoteurBoutonFader2 || repriseMoteurApresBoutonFader2 ||
        (finProtectionMoteurFader2 != 0 &&
         millis() - finProtectionMoteurFader2 < DELAI_PROTECTION_BOUTON)) {
      // Ne pas relancer le moteur juste apres FIRE/STOP.
    } else {
      float positionPhysique2 = lirePositionFader2();
      float ecart2 = consigneFader2 - positionPhysique2;

      bool echoCommandeManuelle2 =
        (millis() - dernierEnvoiManuelFader2 < DELAI_RETOUR_OSC_EOS) &&
        (derniereValeurManuelleEnvoyeeFader2 >= 0.0f) &&
        (fabsf(valeur - derniereValeurManuelleEnvoyeeFader2) < 0.01f) &&
        (fabsf(ecart2) <= SEUIL_ACTIVATION_MOTEUR);

      if (echoCommandeManuelle2) {
        demandeMoteurFader2 = false;
      } else {
        demandeMoteurFader2 = (fabsf(ecart2) > SEUIL_ACTIVATION_MOTEUR);
        referencePositionManuelleFader2 = positionPhysique2;
        valeursEnvoyeesFaders[1] = positionPhysique2 / 100.0f;
        attenteMouvementManuelFader2 = true;
        synchroniserApresMoteurFader2 = false;
      }

      if (!demandeMoteurFader2 && moteurFader2Actif) {
        arreterMoteurFader2();
        synchroniserApresMoteurFader2 = true;
      }
    }
  }

  // Le moteur 3 suit uniquement les retours OSC du fader 3.
  if (numeroFader == 3 && balayageTermine) {
    float nouvelleConsigne3 = valeur * 100.0f;

    if (derniereValeurOSC_Fader3 < 0.0f ||
        fabsf(nouvelleConsigne3 - derniereValeurOSC_Fader3) > 0.2f) {
      derniereValeurOSC_Fader3 = nouvelleConsigne3;
      dernierChangementConsigneFader3 = millis();
    }

    consigneFader3 = nouvelleConsigne3;
    consigneRecueFader3 = true;

    if (protectionMoteurBoutonFader3 || repriseMoteurApresBoutonFader3 ||
        (finProtectionMoteurFader3 != 0 &&
         millis() - finProtectionMoteurFader3 < DELAI_PROTECTION_BOUTON)) {
      // Ne pas relancer le moteur juste apres FIRE/STOP.
    } else {
      float positionPhysique3 = lirePositionFader3();
      float ecart3 = consigneFader3 - positionPhysique3;

      bool echoCommandeManuelle3 =
        (millis() - dernierEnvoiManuelFader3 < DELAI_RETOUR_OSC_EOS) &&
        (derniereValeurManuelleEnvoyeeFader3 >= 0.0f) &&
        (fabsf(valeur - derniereValeurManuelleEnvoyeeFader3) < 0.01f) &&
        (fabsf(ecart3) <= SEUIL_ACTIVATION_MOTEUR);

      if (echoCommandeManuelle3) {
        demandeMoteurFader3 = false;
      } else {
        demandeMoteurFader3 = (fabsf(ecart3) > SEUIL_ACTIVATION_MOTEUR);
        referencePositionManuelleFader3 = positionPhysique3;
        valeursEnvoyeesFaders[2] = positionPhysique3 / 100.0f;
        attenteMouvementManuelFader3 = true;
        synchroniserApresMoteurFader3 = false;
      }

      if (!demandeMoteurFader3 && moteurFader3Actif) {
        arreterMoteurFader3();
        synchroniserApresMoteurFader3 = true;
      }
    }
  }

  // Le moteur 4 suit uniquement les retours OSC du fader 4.
  if (numeroFader == 4 && balayageTermine) {
    float nouvelleConsigne4 = valeur * 100.0f;

    if (derniereValeurOSC_Fader4 < 0.0f ||
        fabsf(nouvelleConsigne4 - derniereValeurOSC_Fader4) > 0.2f) {
      derniereValeurOSC_Fader4 = nouvelleConsigne4;
      dernierChangementConsigneFader4 = millis();
    }

    consigneFader4 = nouvelleConsigne4;
    consigneRecueFader4 = true;

    if (protectionMoteurBoutonFader4 || repriseMoteurApresBoutonFader4 ||
        (finProtectionMoteurFader4 != 0 &&
         millis() - finProtectionMoteurFader4 < DELAI_PROTECTION_BOUTON)) {
      // Ne pas relancer le moteur juste apres FIRE/STOP.
    } else {
      float positionPhysique4 = lirePositionFader4();
      float ecart4 = consigneFader4 - positionPhysique4;

      bool echoCommandeManuelle4 =
        (millis() - dernierEnvoiManuelFader4 < DELAI_RETOUR_OSC_EOS) &&
        (derniereValeurManuelleEnvoyeeFader4 >= 0.0f) &&
        (fabsf(valeur - derniereValeurManuelleEnvoyeeFader4) < 0.01f) &&
        (fabsf(ecart4) <= SEUIL_ACTIVATION_MOTEUR);

      if (echoCommandeManuelle4) {
        demandeMoteurFader4 = false;
      } else {
        demandeMoteurFader4 = (fabsf(ecart4) > SEUIL_ACTIVATION_MOTEUR);
        referencePositionManuelleFader4 = positionPhysique4;
        valeursEnvoyeesFaders[3] = positionPhysique4 / 100.0f;
        attenteMouvementManuelFader4 = true;
        synchroniserApresMoteurFader4 = false;
      }

      if (!demandeMoteurFader4 && moteurFader4Actif) {
        arreterMoteurFader4();
        synchroniserApresMoteurFader4 = true;
      }
    }
  }

  // Le moteur 5 suit uniquement les retours OSC du fader 5.
  if (numeroFader == 5 && balayageTermine) {
    float nouvelleConsigne5 = valeur * 100.0f;

    if (derniereValeurOSC_Fader5 < 0.0f ||
        fabsf(nouvelleConsigne5 - derniereValeurOSC_Fader5) > 0.2f) {
      derniereValeurOSC_Fader5 = nouvelleConsigne5;
      dernierChangementConsigneFader5 = millis();
    }

    consigneFader5 = nouvelleConsigne5;
    consigneRecueFader5 = true;

    if (protectionMoteurBoutonFader5 || repriseMoteurApresBoutonFader5 ||
        (finProtectionMoteurFader5 != 0 &&
         millis() - finProtectionMoteurFader5 < DELAI_PROTECTION_BOUTON)) {
      // Ne pas relancer le moteur juste apres FIRE/STOP.
    } else {
      float positionPhysique5 = lirePositionFader5();
      float ecart5 = consigneFader5 - positionPhysique5;

      bool echoCommandeManuelle5 =
        (millis() - dernierEnvoiManuelFader5 < DELAI_RETOUR_OSC_EOS) &&
        (derniereValeurManuelleEnvoyeeFader5 >= 0.0f) &&
        (fabsf(valeur - derniereValeurManuelleEnvoyeeFader5) < 0.01f) &&
        (fabsf(ecart5) <= SEUIL_ACTIVATION_MOTEUR);

      if (echoCommandeManuelle5) {
        demandeMoteurFader5 = false;
      } else {
        demandeMoteurFader5 = (fabsf(ecart5) > SEUIL_ACTIVATION_MOTEUR);
        referencePositionManuelleFader5 = positionPhysique5;
        valeursEnvoyeesFaders[4] = positionPhysique5 / 100.0f;
        attenteMouvementManuelFader5 = true;
        synchroniserApresMoteurFader5 = false;
      }

      if (!demandeMoteurFader5 && moteurFader5Actif) {
        arreterMoteurFader5();
        synchroniserApresMoteurFader5 = true;
      }
    }
  }

  if (!affichageSuspenduPendantScan) {
    afficherOLED(numeroFader - 1);
  }
}

// =====================================================
// RECEPTION OSC : USB SLIP et/ou Ethernet UDP
// =====================================================
void recevoirOSC() {
  // RX USB : le decodeur SLIP depile les trames et appelle
  // traiterMessageOSC(), exactement comme le chemin UDP ci-dessous.
  // On le sonde meme si Ethernet est actif pour detecter une connexion USB
  // et conserver la priorite USB apres le handshake.
  traiterReceptionUSB();

  // RX Ethernet : meme fonction de traitement OSC que pour USB.
  if (transportOSC == TRANSPORT_ETHERNET) {
    int taille = Udp.parsePacket();
    if (taille > 0) {
      if (taille > 512) {
        while (Udp.available()) Udp.read();
      } else {
        byte paquet[512];
        int n = Udp.read(paquet, sizeof(paquet));
        if (n > 0) traiterMessageOSC(paquet, n);
      }
    }
  }
}

// =====================================================
// VERIFICATION PAGE OCCUPEE
// =====================================================

bool pageContientFader() {

  for (int i = 0; i < NOMBRE_FADERS; i++) {

    if (strlen(noms[i]) > 0) {
      return true;
    }
  }

  return false;
}

// =====================================================
// BALAYAGE DES PAGES OSC
// =====================================================

void balayerPagesOSC() {

  actualiserTransportOSC();
  if (!transportDisponible()) {
    balayageTermine = false;
    affichageSuspenduPendantScan = true;
    afficherAttenteReseau();
    balayageDemarreApresConnexion = false;
    return;
  }

  balayageTermine = false;
  affichageSuspenduPendantScan = true;

  afficherOLEDsBalayage();
  afficherOLEDPage();

  Serial1.println();
  Serial1.println("==================================");
  Serial1.println("RECHERCHE DES 100 PAGES OSC");
  Serial1.println("==================================");

  nombrePagesDisponibles = 0;

  for (int page = 1; page <= MAX_PAGES_OSC; page++) {

    // Effacer les anciens noms
    for (int i = 0; i < NOMBRE_FADERS; i++) {
      noms[i][0] = '\0';
    }

    // Demander la page
    selectionnerPageOSC(page);

    // Attendre les reponses
    unsigned long debut = millis();

    while (millis() - debut < DELAI_SCAN_PAGE) {
      actualiserTransportOSC();
      if (!transportDisponible()) {
        balayageTermine = false;
        affichageSuspenduPendantScan = true;
        balayageDemarreApresConnexion = false;
        reseauRJ45Disponible = false;
        afficherAttenteReseau();
        Serial1.println("Transport OSC perdu : balayage interrompu.");
        return;
      }
      recevoirOSC();
    }

    // Examiner les noms recus
    if (pageContientFader()) {

      if (nombrePagesDisponibles < MAX_PAGES_OSC) {

        pagesDisponibles[nombrePagesDisponibles] = page;
        nombrePagesDisponibles++;
      }

      Serial1.print("Page OSC ");
      Serial1.print(page);
      Serial1.println(" : OCCUPEE");

    } else {

      Serial1.print("Page OSC ");
      Serial1.print(page);
      Serial1.println(" : VIDE");
    }
  }

  Serial1.println();
  Serial1.println("==================================");
  Serial1.print("Pages disponibles : ");
  Serial1.println(nombrePagesDisponibles);
  Serial1.println("==================================");

  // Selectionner la premiere page disponible
  if (nombrePagesDisponibles > 0) {

    indexPageCourante = 0;

    pageOSCCourante =
      pagesDisponibles[indexPageCourante];

    selectionnerPageOSC(pageOSCCourante);

    for (int i = 0; i < NOMBRE_FADERS; i++) {
      noms[i][0] = '\0';
      niveaux[i] = -1;
    }

    unsigned long debut = millis();

    while (millis() - debut < DELAI_CHARGEMENT_PAGE) {
      recevoirOSC();
    }

  } else {

    pageOSCCourante = 1;
    indexPageCourante = 0;

    Serial1.println("ATTENTION : aucune page detectee.");
  }

  affichageSuspenduPendantScan = false;
  balayageTermine = true;

  afficherTousLesOLED();

  Serial1.println("BALAYAGE OSC TERMINE.");
  Serial1.println("FADERWING OPERATIONNEL.");
}

// =====================================================
// NAVIGATION ENTRE LES PAGES
// =====================================================

void allerPageSuivante() {

  if (nombrePagesDisponibles == 0) return;

  indexPageCourante++;

  if (indexPageCourante >= nombrePagesDisponibles) {
    indexPageCourante = 0;
  }

  pageOSCCourante =
    pagesDisponibles[indexPageCourante];

  Serial1.println();
  Serial1.println("===== PAGE SUIVANTE =====");

  selectionnerPageOSC(pageOSCCourante);

  for (int i = 0; i < NOMBRE_FADERS; i++) {
    noms[i][0] = '\0';
    niveaux[i] = -1;
  }

  afficherTousLesOLED();
}

void allerPagePrecedente() {

  if (nombrePagesDisponibles == 0) return;

  if (indexPageCourante == 0) {
    indexPageCourante = nombrePagesDisponibles - 1;
  } else {
    indexPageCourante--;
  }

  pageOSCCourante =
    pagesDisponibles[indexPageCourante];

  Serial1.println();
  Serial1.println("===== PAGE PRECEDENTE =====");

  selectionnerPageOSC(pageOSCCourante);

  for (int i = 0; i < NOMBRE_FADERS; i++) {
    noms[i][0] = '\0';
    niveaux[i] = -1;
  }

  afficherTousLesOLED();
}

// =====================================================
// MISE A JOUR ANTI-REBOND DES BOUTONS DE PAGE
// =====================================================

void actualiserBoutonsPage() {

  bool lecturePrev = digitalRead(PIN_PAGE_PREV);
  bool lectureNext = digitalRead(PIN_PAGE_NEXT);

  if (lecturePrev != lecturePagePrev) {
    lecturePagePrev = lecturePrev;
    tempsPagePrev = millis();
  }

  if (
    millis() - tempsPagePrev >= TEMPS_ANTIREBOND &&
    etatPagePrev != lecturePagePrev
  ) {
    etatPagePrev = lecturePagePrev;
  }

  if (lectureNext != lecturePageNext) {
    lecturePageNext = lectureNext;
    tempsPageNext = millis();
  }

  if (
    millis() - tempsPageNext >= TEMPS_ANTIREBOND &&
    etatPageNext != lecturePageNext
  ) {
    etatPageNext = lecturePageNext;
  }
}

// =====================================================
// LECTURE DES BOUTONS DE PAGE
// =====================================================

void lireBoutonsPage() {

  actualiserBoutonsPage();

  // Si les deux boutons sont appuyes
  if (etatPagePrev == LOW && etatPageNext == LOW) {

    // Annuler les actions simples en attente
    appuiPrevEnAttente = false;
    appuiNextEnAttente = false;

    if (!combinaisonPagesActive) {

      combinaisonPagesActive = true;
      debutCombinaisonPages = millis();

      balayageDeclenche = false;
    }

    // Maintien simultane pendant 3 secondes
    if (
      !balayageDeclenche &&
      millis() - debutCombinaisonPages >= TEMPS_MAINTIEN_SCAN
    ) {

      balayageDeclenche = true;
      combinaisonVerrouillee = true;

      Serial1.println();
      Serial1.println("SCAN OSC DEMANDE PAR LES BOUTONS");

      balayerPagesOSC();
    }

    return;
  }

  // Une combinaison a ete engagee :
  // attendre le relachement complet avant toute action.
  if (combinaisonPagesActive) {

    if (etatPagePrev == HIGH && etatPageNext == HIGH) {

      combinaisonPagesActive = false;
      combinaisonVerrouillee = false;
      balayageDeclenche = false;
    }

    return;
  }

  if (combinaisonVerrouillee) return;

  // Memoriser un appui simple
  static bool ancienEtatPrev = HIGH;
  static bool ancienEtatNext = HIGH;

  // Detection de l'appui PREV
  if (ancienEtatPrev == HIGH && etatPagePrev == LOW) {
    appuiPrevEnAttente = true;
  }

  // Detection de l'appui NEXT
  if (ancienEtatNext == HIGH && etatPageNext == LOW) {
    appuiNextEnAttente = true;
  }

  // Relachement PREV
  if (ancienEtatPrev == LOW && etatPagePrev == HIGH) {

    if (appuiPrevEnAttente && !appuiNextEnAttente) {
      allerPagePrecedente();
    }

    appuiPrevEnAttente = false;
  }

  // Relachement NEXT
  if (ancienEtatNext == LOW && etatPageNext == HIGH) {

    if (appuiNextEnAttente && !appuiPrevEnAttente) {
      allerPageSuivante();
    }

    appuiNextEnAttente = false;
  }

  ancienEtatPrev = etatPagePrev;
  ancienEtatNext = etatPageNext;
}

// =====================================================
// CONFIGURATION INITIALE DE LA BANQUE OSC
// =====================================================

void envoyerConfiguration() {

  const char* adresse = "/eos/fader/1/config/5";

  Serial1.println("Creation de la banque OSC 1...");

  envoyerOSC(adresse);
}

// =====================================================
// CONFIGURATION RESEAU PERSISTANTE + PAGE WEB
// =====================================================

void sauvegarderConfigurationReseau() {
  ConfigurationReseau cfg;
  cfg.signature = SIGNATURE_CONFIG_RESEAU;
  for (uint8_t i = 0; i < 4; i++) {
    cfg.ip[i] = ip[i];
    cfg.masque[i] = subnet[i];
    cfg.ipEOS[i] = eosIP[i];
  }
  cfg.portEcoute = PORT_TEENSY;
  cfg.portDestination = PORT_EOS;
  EEPROM.put(0, cfg);
}

void chargerConfigurationReseau() {
  ConfigurationReseau cfg;
  EEPROM.get(0, cfg);
  if (cfg.signature == SIGNATURE_CONFIG_RESEAU &&
      cfg.portEcoute > 0 && cfg.portEcoute <= 65535 &&
      cfg.portDestination > 0 && cfg.portDestination <= 65535) {
    ip = IPAddress(cfg.ip[0], cfg.ip[1], cfg.ip[2], cfg.ip[3]);
    subnet = IPAddress(cfg.masque[0], cfg.masque[1], cfg.masque[2], cfg.masque[3]);
    eosIP = IPAddress(cfg.ipEOS[0], cfg.ipEOS[1], cfg.ipEOS[2], cfg.ipEOS[3]);
    PORT_TEENSY = cfg.portEcoute;
    PORT_EOS = cfg.portDestination;
  }
}

bool lireAdresseIP(const String &texte, IPAddress &adresse) {
  unsigned int a, b, c, d;
  char reste;
  if (sscanf(texte.c_str(), "%u.%u.%u.%u%c", &a, &b, &c, &d, &reste) != 4) return false;
  if (a > 255 || b > 255 || c > 255 || d > 255) return false;
  adresse = IPAddress((byte)a, (byte)b, (byte)c, (byte)d);
  return true;
}

// Extrait un parametre uniquement s'il est precede de ? ou &.
// Cela evite les collisions entre noms comme "ip" et "eosip".
String valeurParametre(const String &requete, const char *nom) {
  String cle = String(nom) + "=";
  String marqueurQuestion = String("?") + cle;
  String marqueurEt = String("&") + cle;
  int debut = requete.indexOf(marqueurQuestion);
  if (debut >= 0) debut += marqueurQuestion.length();
  else {
    debut = requete.indexOf(marqueurEt);
    if (debut < 0) return "";
    debut += marqueurEt.length();
  }

  int fin = requete.indexOf('&', debut);
  if (fin < 0) fin = requete.indexOf(' ', debut);
  if (fin < 0) fin = requete.length();

  String valeur = requete.substring(debut, fin);
  valeur.replace("+", " ");
  String decodee;
  for (unsigned int i = 0; i < valeur.length(); i++) {
    if (valeur[i] == '%' && i + 2 < valeur.length()) {
      char hex[3] = { valeur[i + 1], valeur[i + 2], 0 };
      char *finHex = nullptr;
      long code = strtol(hex, &finHex, 16);
      if (finHex == hex + 2) decodee += (char)code;
      else decodee += valeur[i];
      i += 2;
    } else decodee += valeur[i];
  }
  return decodee;
}

bool lirePort(const String &texte, uint16_t &port) {
  if (texte.length() == 0) return false;
  char *fin = nullptr;
  unsigned long valeur = strtoul(texte.c_str(), &fin, 10);
  if (*fin != '\0' || valeur < 1 || valeur > 65535) return false;
  port = (uint16_t)valeur;
  return true;
}

void envoyerPageWeb(EthernetClient &client, const String &message = "") {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: text/html; charset=utf-8");
  client.println("Connection: close");
  client.println();
  client.println("<!doctype html><html lang='fr'><head><meta charset='utf-8'>");
  client.println("<meta name='viewport' content='width=device-width,initial-scale=1'>");
  client.println("<title>FaderWing 5 Max</title>");
  client.println("<style>body{font-family:Arial,sans-serif;max-width:520px;margin:30px auto;padding:0 16px;background:#f4f5f7;color:#222}main{background:white;padding:22px;border-radius:12px;box-shadow:0 2px 12px #0001}label{display:block;margin:16px 0 6px}input{box-sizing:border-box;width:100%;padding:11px;font-size:16px;border:1px solid #bbb;border-radius:6px}button{margin-top:22px;padding:12px 18px;background:#1769aa;color:white;border:0;border-radius:6px;font-size:16px;width:100%}.info{color:#1769aa}</style></head><body><main>");
  client.println("<h2>FaderWing 5 Max</h2><p>Configuration reseau</p>");
  if (message.length()) { client.print("<p class='info'>"); client.print(message); client.println("</p>"); }
  client.println("<form action='/save' method='get'>");
  client.print("<label>Adresse IP</label><input name='ip' value='"); client.print(ip); client.println("' required>");
  client.print("<label>Masque de sous-reseau du FaderWing</label><input name='mask' value='"); client.print(subnet); client.println("' required>");
  client.print("<label>Adresse IP de la console EOS</label><input name='eosip' value='"); client.print(eosIP); client.println("' required>");
  client.print("<label>Port UDP d'ecoute du FaderWing</label><input name='listen' type='number' min='1' max='65535' value='"); client.print(PORT_TEENSY); client.println("' required>");
  client.print("<label>Port UDP de destination EOS</label><input name='dest' type='number' min='1' max='65535' value='"); client.print(PORT_EOS); client.println("' required>");
  client.println("<button type='submit'>Enregistrer les parametres</button></form>");
  client.println("<p>Les reglages sont conserves apres extinction. Apres validation, reconnectez-vous a la nouvelle adresse IP si elle a change.</p>");
  client.println("</main></body></html>");
}

void appliquerConfigurationReseau() {
  Udp.stop();
  serveurWebDemarre = false;
  Ethernet.begin(mac, ip, dns, gateway, subnet);
  delay(300);
  Udp.begin(PORT_TEENSY);
  serveurWeb.begin();
  serveurWebDemarre = true;
  reseauRJ45Disponible = false;
  balayageDemarreApresConnexion = false;
  debutDetectionLien = 0;
  balayageTermine = false;
  affichageSuspenduPendantScan = true;
  afficherAttenteReseau();
}

void traiterPageWeb() {
  EthernetClient client = serveurWeb.available();
  if (!client) return;

  // Diagnostic de la connexion : adresse distante et octets bruts recus.
  client.setTimeout(250);
  IPAddress adresseDistante = client.remoteIP();
  Serial1.print("WEB connexion depuis ");
  Serial1.println(adresseDistante);

  // Attendre un peu l'arrivee de la requete sans bloquer la boucle principale.
  unsigned long debutAttente = millis();
  while (client.connected() && !client.available() && millis() - debutAttente < 1200) {
    delay(1);
  }
  if (!client.available()) {
    Serial1.println("WEB : connexion sans donnees, fermeture.");
    client.stop();
    return;
  }

  // Lire la premiere ligne octet par octet. On conserve les 16 premiers
  // octets pour les afficher en hexadecimal (pas de caracteres illisibles).
  String ligne = "";
  uint8_t premiersOctets[16];
  uint8_t nombrePremiersOctets = 0;
  bool finLigne = false;
  debutAttente = millis();
  while (client.connected() && millis() - debutAttente < 1500 && ligne.length() < 512) {
    while (client.available()) {
      int lu = client.read();
      if (lu < 0) break;
      uint8_t octet = (uint8_t)lu;
      if (nombrePremiersOctets < sizeof(premiersOctets)) {
        premiersOctets[nombrePremiersOctets++] = octet;
      }
      if (octet == '\n') { finLigne = true; break; }
      if (octet != '\r') {
        if (octet >= 32 && octet <= 126) ligne += (char)octet;
        else ligne += '?';
      }
    }
    if (finLigne) break;
    delay(1);
  }
  ligne.trim();

  Serial1.print("WEB octets initiaux (HEX) :");
  for (uint8_t i = 0; i < nombrePremiersOctets; i++) {
    Serial1.print(' ');
    if (premiersOctets[i] < 16) Serial1.print('0');
    Serial1.print(premiersOctets[i], HEX);
  }
  Serial1.println();
  Serial1.print("WEB ligne : ");
  Serial1.println(ligne);

  // Une requete HTTP commence par GET ou HEAD. Toute autre trame
  // (TLS/HTTPS, scan reseau, donnees binaires) est ignoree proprement.
  bool requeteHTTP = ligne.startsWith("GET ") || ligne.startsWith("HEAD ");
  if (!requeteHTTP) {
    Serial1.println("WEB : requete non HTTP (ou HTTPS sur port 80), ignoree.");
    client.stop();
    return;
  }

  // Consommer les entetes avec une limite de temps, sans readStringUntil bloquant.
  debutAttente = millis();
  bool finEntetes = false;
  uint8_t sequenceFinEntetes = 0;
  while (client.connected() && millis() - debutAttente < 1500 && !finEntetes) {
    if (client.available()) {
      int c = client.read();
      if (sequenceFinEntetes == 0 && c == '\r') sequenceFinEntetes = 1;
      else if (sequenceFinEntetes == 1 && c == '\n') sequenceFinEntetes = 2;
      else if (sequenceFinEntetes == 2 && c == '\r') sequenceFinEntetes = 3;
      else if (sequenceFinEntetes == 3 && c == '\n') finEntetes = true;
      else sequenceFinEntetes = (c == '\r') ? 1 : 0;
    } else {
      delay(1);
    }
  }

  bool appliquer = false;
  String message = "";

  if (ligne.startsWith("GET /save?")) {
    IPAddress nouvelleIP, nouveauMasque, nouvelleIP_EOS;
    uint16_t nouveauPortEcoute = 0, nouveauPortDestination = 0;
    String vIP = valeurParametre(ligne, "ip");
    String vMasque = valeurParametre(ligne, "mask");
    String vEOSIP = valeurParametre(ligne, "eosip");
    String vEcoute = valeurParametre(ligne, "listen");
    String vDestination = valeurParametre(ligne, "dest");

    Serial1.println("Demande d'enregistrement de configuration reseau.");
    Serial1.print("Champs recus : IP="); Serial1.print(vIP);
    Serial1.print(" MASK="); Serial1.print(vMasque);
    Serial1.print(" EOS="); Serial1.print(vEOSIP);
    Serial1.print(" LISTEN="); Serial1.print(vEcoute);
    Serial1.print(" DEST="); Serial1.println(vDestination);

    bool valeursValides =
      lireAdresseIP(vIP, nouvelleIP) &&
      lireAdresseIP(vMasque, nouveauMasque) &&
      lireAdresseIP(vEOSIP, nouvelleIP_EOS) &&
      lirePort(vEcoute, nouveauPortEcoute) &&
      lirePort(vDestination, nouveauPortDestination);

    if (valeursValides) {
      // Construire puis sauvegarder une configuration temporaire.
      // Les variables actives ne changent qu'apres verification EEPROM.
      ConfigurationReseau cfg;
      cfg.signature = SIGNATURE_CONFIG_RESEAU;
      for (uint8_t i = 0; i < 4; i++) {
        cfg.ip[i] = nouvelleIP[i];
        cfg.masque[i] = nouveauMasque[i];
        cfg.ipEOS[i] = nouvelleIP_EOS[i];
      }
      cfg.portEcoute = nouveauPortEcoute;
      cfg.portDestination = nouveauPortDestination;

      EEPROM.put(0, cfg);
      ConfigurationReseau verification;
      EEPROM.get(0, verification);

      bool eepromOK = verification.signature == cfg.signature &&
        memcmp(&verification, &cfg, sizeof(ConfigurationReseau)) == 0;

      if (eepromOK) {
        ip = nouvelleIP;
        subnet = nouveauMasque;
        eosIP = nouvelleIP_EOS;
        PORT_TEENSY = nouveauPortEcoute;
        PORT_EOS = nouveauPortDestination;
        message = "Enregistrement confirme. Le reseau redemarre avec les nouveaux parametres. Reconnectez-vous a la nouvelle IP si elle a change.";
        appliquer = true;
        Serial1.println("EEPROM OK : nouvelle configuration enregistree.");
      } else {
        message = "ECHEC : la memoire n'a pas confirme l'enregistrement. Ancienne configuration conservee.";
        Serial1.println("ERREUR : verification EEPROM echouee.");
      }
    } else {
      message = "Parametres invalides. Verifiez les 3 adresses IPv4 et les 2 ports (1 a 65535). Rien n'a ete modifie.";
      Serial1.println("ERREUR : un ou plusieurs champs HTTP sont absents ou invalides.");
    }
  } else if (!ligne.startsWith("GET / ") && !ligne.startsWith("GET /HTTP")) {
    message = "Requete non reconnue. Rechargez la page d'accueil.";
  }

  // Toujours envoyer la reponse avant de changer l'adresse IP du Teensy.
  envoyerPageWeb(client, message);
  delay(120);
  client.stop();

  if (appliquer) {
    delay(350);
    appliquerConfigurationReseau();
    Serial1.print("Nouveau serveur web : http://");
    Serial1.println(Ethernet.localIP());
  }
}

// =====================================================
// INITIALISATION GENERALE
// =====================================================

void setup() {

  Serial.begin(115200);
  Serial1.begin(115200);

  // Ne pas bloquer le demarrage pendant une fenetre de plusieurs secondes.
  // Le port USB sera surveille pendant l'initialisation puis a chaque loop().
  traiterReceptionUSB();

  // Le Teensy demarre meme si Eos n'est pas encore lance.

  Serial1.println();
  Serial1.println("==================================");
  Serial1.println("       FADERWING 5 MAX");
  Serial1.println("==================================");

  // I2C
  Serial1.println("Demarrage I2C...");

  Wire.begin();
  Wire.setClock(100000);

  // OLED
  initialiserOLEDs();
  traiterReceptionUSB();
  afficherAttenteReseau();

  // Boutons
  initialiserBoutons();
  traiterReceptionUSB();

  // Faders analogiques
  initialiserFaders();
  traiterReceptionUSB();

  // Drivers des moteurs : sorties desactivees au demarrage.
  initialiserMoteurFader1();
  initialiserMoteurFader2();
  initialiserMoteurFader3();
  initialiserMoteurFader4();
  initialiserMoteurFader5();
  traiterReceptionUSB();

  // Charger les parametres reseau sauvegardes avant de demarrer Ethernet.
  chargerConfigurationReseau();
  traiterReceptionUSB();

  // Choix du mode : seul le handshake ETCOSC? valide selectionne USB.
  // Sans handshake, le fonctionnement Ethernet reste disponible.
  traiterReceptionUSB();
  if (transportOSC == TRANSPORT_USB) {
    Serial1.println("MODE USB : Ethernet, UDP et page web desactives.");
    Udp.stop();
    serveurWebDemarre = false;
  } else {
    Serial1.println();
    Serial1.println("Demarrage Ethernet non bloquant (mode sans USB)...");
    // IMPORTANT : NativeEthernet.cpp doit etre patche pour supprimer
    // son attente bloquante while(!link_status). Voir le fichier PATCH.
    // Le lien PHY est ensuite suivi en continu dans loop().
    Ethernet.begin(mac, ip, dns, gateway, subnet);
    traiterReceptionUSB();

    // Si Eos s'est connecte pendant l'initialisation, USB prend la main.
    if (transportOSC == TRANSPORT_USB) {
      Udp.stop();
      serveurWebDemarre = false;
      Serial1.println("USB detecte : services Ethernet/web desactives.");
    } else {
      Serial1.print("IP Teensy : ");
      Serial1.println(Ethernet.localIP());

      if (Udp.begin(PORT_TEENSY)) {
        Serial1.print("Reception UDP active sur port ");
        Serial1.println(PORT_TEENSY);
      } else {
        Serial1.println("ERREUR ouverture UDP : nouvelle tentative au prochain demarrage.");
      }

      serveurWeb.begin();
      serveurWebDemarre = true;
      Serial1.print("Page web : http://");
      Serial1.println(ip);
      actualiserTransportOSC();
      if (!transportDisponible()) afficherAttenteReseau();
    }
  }
}

// =====================================================
// BOUCLE PRINCIPALE
// =====================================================

void loop() {

  // Priorite absolue a la reception USB : le handshake reste surveille
  // meme si le lien RJ45 est absent ou si Ethernet a deja ete initialise.
  traiterReceptionUSB();
  actualiserTransportOSC();

  // Les paquets UDP ne sont lus que si Ethernet est le transport selectionne.
  if (transportOSC == TRANSPORT_ETHERNET) {
    int tailleUDP = Udp.parsePacket();
    if (tailleUDP > 0) {
      if (tailleUDP > 512) {
        while (Udp.available()) Udp.read();
      } else {
        byte paquetUDP[512];
        int lusUDP = Udp.read(paquetUDP, sizeof(paquetUDP));
        if (lusUDP > 0) traiterMessageOSC(paquetUDP, lusUDP);
      }
    }
  }

  // Le serveur web reste actif uniquement en mode Ethernet.
  if (transportOSC != TRANSPORT_USB &&
      serveurWebDemarre && Ethernet.linkStatus() == LinkON) {
    traiterPageWeb();
  }

  bool lienPresent = transportDisponible();

  if (!lienPresent) {
    if (reseauRJ45Disponible || balayageTermine || !affichageSuspenduPendantScan) {
      reseauRJ45Disponible = false;
      balayageTermine = false;
      affichageSuspenduPendantScan = true;
      balayageDemarreApresConnexion = false;
      nombrePagesDisponibles = 0;
      for (uint8_t i = 0; i < NOMBRE_FADERS; i++) {
        noms[i][0] = '\0';
        niveaux[i] = -1.0f;
      }
      afficherAttenteReseau();
      Serial1.println("Attente connexion OSC : lancer ETC Eos en USB ou connecter Ethernet.");
    }
    debutDetectionLien = 0;
  } else if (transportOSC == TRANSPORT_USB) {
    // USB valide : pas d'attente reseau Ethernet.
    if (!reseauRJ45Disponible) {
      reseauRJ45Disponible = true;
      debutDetectionLien = 0;
      Serial1.println("OSC USB actif : pas d'attente reseau Ethernet.");
    }

    if (!balayageDemarreApresConnexion) {
      balayageDemarreApresConnexion = true;
      envoyerConfiguration();
      delay(50);
      balayerPagesOSC();
      if (balayageTermine) {
        Serial1.println("FADERWING OPERATIONNEL EN USB.");
        Serial1.print("Pages detectees : ");
        Serial1.println(nombrePagesDisponibles);
      }
    }
  } else {
    // Ethernet conserve sa detection physique stable de 500 ms.
    if (!reseauRJ45Disponible) {
      if (debutDetectionLien == 0) debutDetectionLien = millis();
      if (millis() - debutDetectionLien >= DELAI_STABILITE_LIEN) {
        reseauRJ45Disponible = true;
        Serial1.println("Transport Ethernet disponible.");
      }
    }

    if (reseauRJ45Disponible && !balayageDemarreApresConnexion) {
      balayageDemarreApresConnexion = true;
      envoyerConfiguration();
      delay(300);
      balayerPagesOSC();
      if (balayageTermine) {
        Serial1.println("FADERWING OPERATIONNEL.");
        Serial1.print("Pages detectees : ");
        Serial1.println(nombrePagesDisponibles);
      }
    }
  }

  lireBoutons();

  if (reseauRJ45Disponible && balayageTermine) {
    lireBoutonsPage();
  }

  lireFaders();

  // La reception OSC est deja faite sans condition au debut de loop().
  reprendreSuiviMoteurApresBouton();
  reprendreSuiviMoteurApresBoutonFader2();
  mettreAJourMoteurFader1();
  mettreAJourMoteurFader2();
  reprendreSuiviMoteurApresBoutonFader3();
  mettreAJourMoteurFader3();
  reprendreSuiviMoteurApresBoutonFader4();
  mettreAJourMoteurFader4();
  reprendreSuiviMoteurApresBoutonFader5();
  mettreAJourMoteurFader5();

  // Les OLED sont rafraichis apres la regulation des cinq moteurs.
  actualiserOLEDPhysiques();
}
