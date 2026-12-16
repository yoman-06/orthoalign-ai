// OrthoAlign AI — S0 à S5, sans bielles. Moniteur série 115200, fin de ligne.
#include "Banc.h"
using namespace banc;
Ligne entree;
int id=-1, bas=1350, haut=1650, demande=1500, applique=0;
unsigned long clockPas=0;
void aide(){
 Serial.println("s 0..5 | on | off | acquit | + | - | us N | plage BAS HAUT");
 Serial.println("note 45 | note 90 | note 135 | note home | sens 1 ou sens -1");
 Serial.println("angle N (47..133) | etat | liste | sauver | aide");
}
void etat(){Serial.printf("S%d : consigne %d us / %u ticks ; applique %d ticks ; plage %d..%d ; OE %s\n",id,demande,ticks(demande),applique,bas,haut,actif?"actif":"coupe");}
void liste(){
 for(int i=0;i<N;i++){auto m=dossier.s[i];Serial.printf("S%d CH%d | 45=%d 90=%d 135=%d home=%d us | sens=%d | %s\n",i,i,m.u45,m.u90,m.u135,m.home,m.sens,valide(m)?"complet":"incomplet (0 = vide)");}
}
bool viser(int u){
 if(!actif||u<bas||u>haut){Serial.println("Refus : sortie inactive ou impulsion hors plage.");return false;}
 demande=u;etat();return true;
}
void commande(char* texte){
 char* w[4];int k=mots(texte,w,4),v=0,b=0;if(k<1)return;
 const String cmd(w[0]);bool un=k==2&&entier(w[1],v);
 if(cmd=="aide"&&k==1){aide();return;}
 if(cmd=="off"&&k==1){couper();Serial.println("OE coupe. Soutenir la charge.");return;}
 if(cmd=="acquit"&&k==1){Serial.println(acquitter()?"Acquitte, sorties coupees.":"Verifier boucle AU / I2C.");return;}
 if(cmd=="liste"&&k==1){liste();return;}
 if(cmd=="sauver"&&k==1){Serial.println(sauver()?"Mesures enregistrees en NVS.":"Echec ecriture NVS.");return;}
 if(cmd=="s"&&un&&v>=0&&v<N){
   couper();id=v;bas=1350;haut=1650;demande=1500;applique=0;etat();return;
 }
 if(id<0){Serial.println("Selectionner avec s 0 ... s 5.");return;}
 Mesure& m=dossier.s[id];
 if(cmd=="etat"&&k==1){etat();return;}
 if(cmd=="on"&&k==1){
   if(actif){etat();return;}if(arret()||!pret){Serial.println("AU ou I2C : impossible.");return;}
   demande=(m.home>=bas&&m.home<=haut)?m.home:1500;
   if(demande<bas||demande>haut){Serial.println("La plage doit inclure la position de demarrage.");return;}
   applique=ticks(demande);if(individuel(id,applique)&&ouvrir())etat();return;
 }
 if(cmd=="plage"&&k==3&&entier(w[1],v)&&entier(w[2],b)&&v>=PULSE_MIN&&b<=PULSE_MAX&&v<b&&v<=demande&&demande<=b){
   bas=v;haut=b;etat();return;
 }
 if(cmd=="us"&&un){viser(v);return;}
 if((cmd=="+"||cmd=="-")&&k==1){viser(demande+(cmd=="+"?5:-5));return;}
 if(cmd=="angle"&&un&&v>=47&&v<=133&&trois(m)){viser(lroundf(usDe(m,v)));return;}
 if(cmd=="sens"&&un&&abs(v)==1){m.sens=v;Serial.println("Sens saisi. Taper sauver.");return;}
 if(cmd=="note"&&k==2){
   if(!actif||applique!=ticks(demande)){Serial.println("Attendre la fin de la rampe puis verifier le rapporteur.");return;}
   String rep(w[1]);
   if(rep=="45")m.u45=demande;else if(rep=="90")m.u90=demande;else if(rep=="135")m.u135=demande;else if(rep=="home")m.home=demande;else{aide();return;}
   Serial.printf("S%d : %s = %d us. Taper sauver.\n",id,w[1],demande);return;
 }
 Serial.println("Commande ou valeur refusee. Taper aide.");
}
void setup(){lancer();Serial.begin(115200);delay(100);bool lu=charger();
 Serial.println("\nCalibration P09 — SANS BIELLES. OE coupe.");
 Serial.println(lu?"Dossier NVS charge.":"Aucune calibration chargee.");aide();}
void loop(){arret();if(entree.lire())commande(entree.texte);
 if(actif&&millis()-clockPas>=30){clockPas=millis();int dest=ticks(demande);
   if(applique!=dest){int suiv=applique+(dest>applique?1:-1);
     if(individuel(id,suiv)){applique=suiv;if(applique==dest)Serial.printf("Atteint : %d ticks (%.1f us nominales).\n",applique,applique*PERIODE_US/4096);}}
 }}
