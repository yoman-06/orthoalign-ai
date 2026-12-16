#include "Banc.h"
#include "Geometrie.h"

using namespace banc;

constexpr double CARRIAGE_MAX_MM = 10.074385; // Estimation P06/P07, à remplacer après mesure.
constexpr int S7_STEP_US = 5; // toutes les 20 ms
constexpr int S7_SETTLE_MS = 350;
constexpr int POSE_STEPS = 160;
static_assert(CARRIAGE_MAX_MM > 0, "Course non positive");

Ligne entree;
const char* axes[] = {"x", "y", "z", "roll", "pitch", "yaw"};

const int PAS = 45;
const int PAS_COMBO = 160;
const int DT_MS = 20;
const int PAUSE_MS = 150;
const int MAX_STEP = 10;

int dernier[6] = {};
double poseActuelle[6] = {}, posePause[6] = {};

int mode = 0, axe = -1, sensEssai = 1, indice = 0, etapeAuto = 0;
bool enCours = false, retourSeul = false, enAttente = false;
unsigned long dernierPas = 0, debutAttente = 0;

void aide() {
  Serial.println("PING | STOP | HOME | S7_US us | S7_MM mm | POSE x y z rx ry rz | ALIGN mm x y z rx ry rz");
  Serial.println("armer | start (auto 12 axes + 6-DOF) | combo (6-DOF seul)");
  Serial.println("test x + | apercu x + | pause | retour | off | acquit | liste");
}

bool mesuresOK() {
  for (int i = 0; i < N; i++) {
    if (!valide(dossier.s[i])) return false;
  }
  return true;
}

bool convertir(const geo::Resultat& r, int dest[], bool bavard) {
  for (int i = 0; i < N; i++) {
    const Mesure& m = dossier.s[i];

    if (!valide(m)) {
      if (bavard) Serial.printf("S%d : calibration incomplete.\n", i);
      return false;
    }

    float theta = angleDe(m, m.home) + m.sens * r.delta[i];
    float uCmd = usDe(m, theta);

    if (!isfinite(uCmd) || uCmd < 550.0f || uCmd > 2450.0f) {
      if (bavard) Serial.printf("S%d : garde PWM 550..2450 us.\n", i);
      return false;
    }

    dest[i] = ticks(uCmd);
    double u = dest[i] * PERIODE_US / 4096.0;

    if (u < 550.0 || u > 2450.0) {
      if (bavard) Serial.printf("S%d : garde quantification.\n", i);
      return false;
    }
  }
  return true;
}

void calculerPoseMono(int ax, int dir, int idx, double p[6]) {
  for (int i = 0; i < 6; i++) p[i] = 0.0;

  if (ax >= 0) {
    double t = idx / (double)PAS;
    double amp = (dir > 0) ? geo::AMP_PLUS[ax] : geo::AMP_MOINS[ax];
    p[ax] = dir * amp * t * t * (3.0 - 2.0 * t);
  }
}

void calculerPoseCombo(int idx, double p[6]) {
  const double PI2 = 6.283185307179586;
  double u   = idx / (double)PAS_COMBO;
  double env = 0.5 * (1.0 - cos(PI2 * u)); // 0 au départ et 0 à la fin
  double phi = 2.0 * PI2 * u;              // 2 cycles complets simultanés
  p[0] = -0.5 * env + 3.5 * env * sin(phi); // X (mm)
  p[1] =  9.2 * env * cos(phi);             // Y (mm)
  p[2] =  9.5 * env * sin(phi);             // Z (mm)
  p[3] =  8.2 * env * sin(PI2 * u);         // Roll (deg)
  p[4] =  3.3 * env * sin(phi);             // Pitch (deg)
  p[5] =  3.3 * env * cos(phi);             // Yaw (deg)
}

bool appliquerPose(const double p[6], bool premier = false) {
  geo::Resultat r{};
  int dest[6];

  if (!geo::calcul(p, r)) {
    Serial.printf("Rejet : %s (jambe %d).\n", r.motif, r.jambe);
    return false;
  }

  if (!convertir(r, dest, true)) return false;

  if (!premier) {
    for (int i = 0; i < N; i++) {
      if (abs(dernier[i] - dest[i]) > MAX_STEP) {
        Serial.printf("Rejet : vitesse S%d (%d ticks).\n", i, abs(dernier[i] - dest[i]));
        return false;
      }
    }
  }

  if (!trame(dest)) return false;

  memcpy(dernier, dest, sizeof(dernier));
  memcpy(poseActuelle, p, sizeof(poseActuelle));
  return true;
}

bool preValiderMono(int ax, int dir) {
  int avant[6];
  memcpy(avant, dernier, sizeof(avant));

  for (int k = 0; k <= PAS; k++) {
    double p[6];
    geo::Resultat r{};
    int d[6];

    calculerPoseMono(ax, dir, k, p);
    if (!geo::calcul(p, r) || !convertir(r, d, true) || arret()) return false;

    for (int i = 0; i < N; i++) {
      if (abs(d[i] - avant[i]) > MAX_STEP) {
        Serial.printf("Rejet vitesse S%d.\n", i);
        return false;
      }
      avant[i] = d[i];
    }
  }
  return true;
}

bool preValiderCombo() {
  int avant[6];
  memcpy(avant, dernier, sizeof(avant));

  for (int k = 0; k <= PAS_COMBO; k++) {
    double p[6];
    geo::Resultat r{};
    int d[6];

    calculerPoseCombo(k, p);
    if (!geo::calcul(p, r) || !convertir(r, d, true) || arret()) return false;

    for (int i = 0; i < N; i++) {
      if (abs(d[i] - avant[i]) > MAX_STEP) {
        Serial.printf("Rejet vitesse combo S%d.\n", i);
        return false;
      }
      avant[i] = d[i];
    }
  }
  return true;
}

void apercu(int ax, int dir) {
  double p[6];
  calculerPoseMono(ax, dir, PAS, p);
  geo::Resultat r{};

  if (!geo::calcul(p, r)) {
    Serial.printf("Rejet : %s\n", r.motif);
    return;
  }

  int dest[6];
  bool ok = convertir(r, dest, false);
  Serial.printf("Sommet %s %+.2f ; kappa %.2f\n", axes[ax], p[ax], r.kappa);

  for (int i = 0; i < N; i++) {
    Serial.printf("S%d : %+.2f deg", i, r.delta[i]);
    if (ok) Serial.printf(" ; %d ticks", dest[i]);
    Serial.println();
  }
}

void lancerEtapeAuto(int e) {
  etapeAuto = e;
  indice = 0;
  retourSeul = false;
  enAttente = false;

  if (e < 12) {
    axe = e / 2;
    sensEssai = (e % 2 == 0) ? 1 : -1;
    Serial.printf("[AUTO %d/13] %s %s\n", e + 1, axes[axe], sensEssai > 0 ? "+" : "-");
  } else {
    axe = -1;
    Serial.println("[AUTO 13/13] === 6-DOF COMBINE (X+Y+Z+Roll+Pitch+Yaw) ===");
  }

  dernierPas = millis();
}

void stopTout() {
  enCours = false;
  enAttente = false;
  mode = 0;
  axe = -1;
  indice = 0;
}

int s7Us = S7_HOME_US, cibleUs = S7_HOME_US;
int phaseJet = 0, etapeJet = 0, precedentJet[6];
unsigned long tempsJet = 0;
double origineJet[6], cibleJet[6];
bool avecPose = false;
char reponseJet[90];

bool nombreJet(const char* s, double& x) {
  if (!*s || strspn(s, "+-0123456789.eE") != strlen(s)) return false;
  char* fin;
  errno=0;
  x=strtod(s,&fin);
  return !errno && fin!=s && !*fin && isfinite(x);
}
int versUs(double mm) {
  double x=constrain(mm,0.0,CARRIAGE_MAX_MM);
  return S7_HOME_US-(int)lround((S7_HOME_US-S7_MIN_US)*x/CARRIAGE_MAX_MM);
}
void finJet(const char* msg) {
  phaseJet=0;
  Serial.println(msg);
}
void pointJet(int k,double* p) {
  double t=(double)k/POSE_STEPS;
  t=t*t*(3-2*t);
  for(int i=0;i<N;++i) p[i]=(k==POSE_STEPS ? cibleJet[i] : origineJet[i]+(cibleJet[i]-origineJet[i])*t);
}
void avancerJet() {
  if(arret() || !actif || !pret){couper();finJet("ERR DISARMED");return;}
  if(phaseJet==1){
    // Un point par passage : STOP reste lisible pendant la prévalidation de toute la trajectoire.
    double p[6]; int d[6]; geo::Resultat r{};
    pointJet(++etapeJet,p);
    if(!geo::calcul(p,r)){finJet("ERR IK");return;}
    for(int i=0;i<N;i++){
      const Mesure &m=dossier.s[i];
      double a=angleDe(m,m.home)+m.sens*r.delta[i];
      if(!isfinite(a)||a<47||a>133){finJet("ERR LIMIT");return;}
    }
    if(!convertir(r,d,false)){finJet("ERR LIMIT");return;}
    for(int i=0;i<N;i++){
      if(abs(d[i]-precedentJet[i])>MAX_STEP){finJet("ERR LIMIT");return;}
      precedentJet[i]=d[i];
    }
    if(etapeJet==POSE_STEPS){phaseJet=2;etapeJet=0;tempsJet=millis();}
    return;
  }
  unsigned long dt=millis()-tempsJet;
  if(phaseJet==3 || phaseJet==5){
    if(dt<S7_SETTLE_MS)return;
    if(phaseJet==5 || !avecPose){finJet(reponseJet);return;}
    phaseJet=4;tempsJet=millis();return;
  }
  if(dt<(unsigned long)DT_MS)return;
  tempsJet=millis();
  if(phaseJet==2){
    if(cibleUs==s7Us){if(avecPose)phaseJet=4;else finJet(reponseJet);return;}
    int u=s7Us+constrain(cibleUs-s7Us,-S7_STEP_US,S7_STEP_US);
    if(!ecrireS7(u)){couper();finJet("ERR I2C");return;}
    s7Us=u;
    if(s7Us==cibleUs)phaseJet=3;
    return;
  }
  double p[6];pointJet(++etapeJet,p);
  if(!appliquerPose(p)){couper();finJet(pret?"ERR IK":"ERR I2C");return;}
  if(etapeJet==POSE_STEPS)phaseJet=5;
}

bool protocole(char* texte) {
  char copie[sizeof(entree.texte)];
  strcpy(copie,texte);
  char* w[9]={};
  int n=mots(copie,w,9);
  if(n==0)return true;
  const char* op=w[0];
  if(!strcmp(op,"stop")){
    couper();phaseJet=0;stopTout();Serial.println("OK STOP");return true;
  }
  if(n<0){Serial.println("ERR FORMAT");return true;}
  if(!strcmp(op,"ping")&&n==1){Serial.println("PONG");return true;}
  if(!strcmp(op,"off")&&n==1){phaseJet=0;return false;}
  if(!strcmp(op,"etat")&&n==1){
    Serial.printf("STATE %d %d %d %.6f\n",int(actif && pret && !arret()),int(phaseJet||enCours),s7Us,CARRIAGE_MAX_MM);
    return true;
  }
  if(phaseJet){
    if(n==1 && !strcmp(op,"pause")){finJet("ERR PAUSE");return true;}
    Serial.println("ERR BUSY");return true;
  }
  bool home=!strcmp(op,"home"), us=!strcmp(op,"s7_us"), mm=!strcmp(op,"s7_mm");
  bool pose=!strcmp(op,"pose"), align=!strcmp(op,"align");
  if(!(home||us||mm||pose||align)){
    if(!strcmp(op,"ping")){Serial.println("ERR FORMAT");return true;}
    return false;
  }
  if(n!=(home?1:pose?7:align?8:2)){Serial.println("ERR FORMAT");return true;}
  if(enCours){Serial.println("ERR BUSY");return true;}
  if(arret()||!actif||!pret||!mesuresOK()){Serial.println("ERR DISARMED");return true;}
  cibleUs=home?S7_HOME_US:s7Us;
  if(us){
    int u;
    if(!entier(w[1],u)){Serial.println("ERR FORMAT");return true;}
    cibleUs=constrain(u,S7_MIN_US,S7_HOME_US);
    snprintf(reponseJet,sizeof reponseJet,"OK S7_US %d",cibleUs);
  }
  if(mm||align){
    double x;
    if(!nombreJet(w[1],x)){Serial.println("ERR FORMAT");return true;}
    if(x<0||x>CARRIAGE_MAX_MM){Serial.println("ERR LIMIT");return true;}
    cibleUs=versUs(x);
    snprintf(reponseJet,sizeof reponseJet,"OK S7_MM %.6f",x);
  }
  avecPose=pose||align||home;
  if(avecPose){
    for(int i=0;i<N;i++){
      double v=0;
      if(!home&&!nombreJet(w[i+(align?2:1)],v)){Serial.println("ERR FORMAT");return true;}
      if(v < -geo::AMP_MOINS[i] || v > geo::AMP_PLUS[i]){Serial.println("ERR LIMIT");return true;}
      cibleJet[i]=v; origineJet[i]=poseActuelle[i]; precedentJet[i]=dernier[i];
    }
    strcpy(reponseJet,home?"OK HOME":align?"OK ALIGN":"OK POSE");
  }
  phaseJet=avecPose?1:2; etapeJet=0; tempsJet=millis();
  return true;
}

void commande(char* texte) {
  if (protocole(texte)) return;
  char* w[4];
  int n = mots(texte, w, 4);
  if (n < 1) return;

  String c(w[0]);

  if (c == "aide" && n == 1) {
    aide();
    return;
  }

  if (c == "off" && n == 1) {
    couper();
    stopTout();
    Serial.println("OE coupe ; soutenir P11 avant armer.");
    return;
  }

  if (c == "acquit" && n == 1) {
    stopTout();
    Serial.println(acquitter() ? "Acquitte ; taper armer." : "AU ou I2C.");
    return;
  }

  if (c == "liste" && n == 1) {
    for (int i = 0; i < N; i++) {
      auto m = dossier.s[i];
      Serial.printf("S%d : %d / %d / %d us ; home=%d ; m=%d ; %s\n",
                    i, m.u45, m.u90, m.u135, m.home, m.sens,
                    valide(m) ? "OK" : "incomplet");
    }
    return;
  }

  if (c == "armer" && (n == 1 || n == 2)) {
    if (actif) {
      Serial.println("Deja arme.");
      return;
    }
    if (arret() || !pret || !mesuresOK()) {
      Serial.println("Verifier AU, I2C et calibrations.");
      return;
    }

    int initial=s7Us;
    if(n==2 && (!entier(w[1],initial)||initial<S7_MIN_US||initial>S7_HOME_US)){
      Serial.println("ERR LIMIT");return;
    }
    s7Us=initial;
    double homeP[6] = {};
    if (appliquerPose(homeP, true) && ecrireS7(s7Us) && ouvrir()) {
      stopTout();
      Serial.println("Arme a Home P11.");
      if(s7Us!=S7_HOME_US){
        cibleUs=S7_HOME_US;avecPose=false;tempsJet=millis();phaseJet=2;
        strcpy(reponseJet,"OK S7_US 1500");
      }
    }
    return;
  }

  if (c == "pause" && n == 1) {
    enCours = false;
    enAttente = false;
    Serial.println("Pause. Taper 'retour' pour revenir a Home, ou 'off'.");
    return;
  }

  if (c == "retour" && n == 1 && actif && !enCours) {
    memcpy(posePause, poseActuelle, sizeof(posePause));
    mode = 4;
    indice = 0;
    enCours = true;
    dernierPas = millis();
    Serial.println("Retour progressif vers Home...");
    return;
  }

  if (c == "start" && n == 1) {
    if (!actif || enCours) {
      Serial.println("Taper 'armer' d'abord (ou attendre fin/pause).");
      return;
    }

    Serial.println("Verification des 13 trajectoires...");
    for (int e = 0; e < 12; e++) {
      if (!preValiderMono(e / 2, (e % 2 == 0) ? 1 : -1)) return;
    }
    if (!preValiderCombo()) return;

    mode = 3;
    enCours = true;
    lancerEtapeAuto(0);
    return;
  }

  if (c == "combo" && n == 1) {
    if (!actif || enCours) {
      Serial.println("Taper 'armer' d'abord.");
      return;
    }
    if (!preValiderCombo()) return;

    mode = 2;
    indice = 0;
    enCours = true;
    dernierPas = millis();
    Serial.println("=== 6-DOF COMBINE en cours ===");
    return;
  }

  if ((c == "test" || c == "apercu") && n == 3) {
    int ax = -1;
    int dir = strcmp(w[2], "+") == 0 ? 1 : (strcmp(w[2], "-") == 0 ? -1 : 0);

    for (int i = 0; i < N; i++) {
      if (strcmp(w[1], axes[i]) == 0) ax = i;
    }

    if (ax < 0 || dir == 0) {
      aide();
      return;
    }
    if (c == "apercu") {
      apercu(ax, dir);
      return;
    }
    if (!actif || enCours) {
      Serial.println("Armer a Home d'abord.");
      return;
    }
    if (!preValiderMono(ax, dir)) return;

    mode = 1;
    axe = ax;
    sensEssai = dir;
    indice = 0;
    retourSeul = false;
    enCours = true;
    dernierPas = millis();
    Serial.printf("Test %s %s en cours.\n", axes[ax], dir > 0 ? "+" : "-");
    return;
  }

  aide();
}

void setup() {
  lancer();
  Serial.begin(115200);
  delay(100);
  charger();
  if (pret && !arret()) ecrireS7(S7_HOME_US); // OE reste haut avant armer
  Serial.println("\nTest 6-DOF P09 (Mode Rapide + AUTO) — OE coupe.");
  aide();
}

void loop() {
  if (arret()) { if (phaseJet) finJet("ERR AU"); stopTout(); }
  if (entree.lire()) commande(entree.texte);
  if (phaseJet) { avancerJet(); return; }
  if (!actif || !enCours) return;

  if (enAttente) {
    if (millis() - debutAttente >= PAUSE_MS) lancerEtapeAuto(etapeAuto + 1);
    return;
  }

  if (millis() - dernierPas < DT_MS) return;
  dernierPas = millis();

  double p[6];

  if (mode == 1) {
    int suiv = retourSeul ? max(0, indice - 1) : min(PAS, indice + 1);
    calculerPoseMono(axe, sensEssai, suiv, p);
    if (!appliquerPose(p)) {
      stopTout();
      return;
    }

    indice = suiv;
    if (indice == PAS) {
      retourSeul = true;
    } else if (indice == 0 && retourSeul) {
      stopTout();
      Serial.println("Retour Home termine.");
    }
  } else if (mode == 2) {
    int suiv = min(PAS_COMBO, indice + 1);
    calculerPoseCombo(suiv, p);
    if (!appliquerPose(p)) {
      stopTout();
      return;
    }

    indice = suiv;
    if (indice == PAS_COMBO) {
      stopTout();
      Serial.println("6-DOF combine termine (Home).");
    }
  } else if (mode == 3) {
    if (etapeAuto < 12) {
      int suiv = retourSeul ? max(0, indice - 1) : min(PAS, indice + 1);
      calculerPoseMono(axe, sensEssai, suiv, p);
      if (!appliquerPose(p)) {
        stopTout();
        return;
      }

      indice = suiv;
      if (indice == PAS) {
        retourSeul = true;
      } else if (indice == 0 && retourSeul) {
        enAttente = true;
        debutAttente = millis();
      }
    } else {
      int suiv = min(PAS_COMBO, indice + 1);
      calculerPoseCombo(suiv, p);
      if (!appliquerPose(p)) {
        stopTout();
        return;
      }

      indice = suiv;
      if (indice == PAS_COMBO) {
        stopTout();
        Serial.println("=== SEQUENCE AUTO TERMINEE (Home) ===");
      }
    }
  } else if (mode == 4) {
    int suiv = min(PAS, indice + 1);
    double t = suiv / (double)PAS;
    double k = 1.0 - t * t * (3.0 - 2.0 * t);

    for (int i = 0; i < 6; i++) p[i] = posePause[i] * k;
    if (!appliquerPose(p)) {
      stopTout();
      return;
    }

    indice = suiv;
    if (indice == PAS) {
      stopTout();
      Serial.println("Retour Home termine.");
    }
  }
}