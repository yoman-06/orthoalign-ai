#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>
#include <ctype.h>
#include <errno.h>

namespace banc {
constexpr uint8_t PCA=0x40, OE=23, AU=27;
constexpr int N=6, PULSE_MIN=500, PULSE_MAX=2500;
// Période mesurée à l'oscilloscope si disponible. Modifier dans les DEUX sketches,
// puis refaire la calibration. Toute modification invalide l'ancien enregistrement.
constexpr uint32_t PERIODE_NS=20000000;
constexpr float PERIODE_US=PERIODE_NS/1000.0f;
constexpr uint32_t MAGIC=0x50303932;
struct Mesure { int16_t u45,u90,u135,home,sens; };
struct Dossier { uint32_t version,periode; Mesure s[N]; uint32_t somme; };
static Dossier dossier{};
static volatile bool coupe=false;
static bool actif=false, pret=false;
static void IRAM_ATTR surAU(){ coupe=true; }
inline void couper(){digitalWrite(OE,HIGH);actif=false;}
inline bool arret(){ if(digitalRead(AU)==HIGH) coupe=true; if(coupe) couper(); return coupe; }
inline bool acquitter(){
  couper();
  if(digitalRead(AU)==HIGH || !pret) return false;
  coupe=false; return !arret();
}
inline bool ouvrir(){if(!pret||arret()) return false; digitalWrite(OE,LOW);actif=true;return !arret();}
inline bool ecrire(uint8_t reg,const uint8_t *data,size_t len){
  Wire.beginTransmission(PCA);Wire.write(reg);
  bool ok=Wire.write(data,len)==len; uint8_t code=Wire.endTransmission();
  if(!ok || code!=0){couper();pret=false;Serial.println("DEFAUT I2C : sorties coupees. Verifier puis redemarrer.");return false;}
  return true;
}
inline bool registre(uint8_t r,uint8_t v){return ecrire(r,&v,1);}
inline uint16_t ticks(float us){return (uint16_t)lroundf(us*4096.0f/PERIODE_US);}
inline void lancer(){
  digitalWrite(OE,HIGH);pinMode(OE,OUTPUT);couper();
  pinMode(AU,INPUT_PULLUP);attachInterrupt(digitalPinToInterrupt(AU),surAU,RISING);
  coupe=digitalRead(AU)==HIGH;
  Wire.begin(21,22,100000);Wire.setTimeOut(15);
  // /OE haut; désactive chaque canal, y compris ceux laissés libres.
  if(!registre(0x00,0x30)||!registre(0xFE,121)||!registre(0x01,0x04)) return;
  uint8_t off[4]={0,0,0,0x10};
  for(int c=0;c<16;c++) if(!ecrire(0x06+4*c,off,4)) return;
  if(!registre(0x00,0x20)) return;
  delay(2);pret=registre(0x00,0xA0);
}
inline bool trame(const int *val){
  if(!pret||arret()) return false;
  uint8_t buf[4*N]={};
  for(int i=0;i<N;i++){if(val[i]<-1||val[i]>4095)return false;
    buf[4*i+2]=val[i]<0?0:(val[i]&255);
    buf[4*i+3]=val[i]<0?0x10:(val[i]>>8);}
  return ecrire(0x06,buf,sizeof(buf)); // AI, OCH=0 : un seul STOP pour six canaux
}
constexpr uint8_t S7_CH=6;
constexpr int S7_MIN_US=950, S7_HOME_US=1500;
inline bool ecrireS7(int us){
  if(!pret || arret()) return false;
  us = constrain(us, S7_MIN_US, S7_HOME_US);
  // Arrondir vers l'intérieur aux deux extrémités.
  int bas=(int)ceil(S7_MIN_US*4096.0/PERIODE_US);
  int haut=(int)floor(S7_HOME_US*4096.0/PERIODE_US);
  int val=ticks(us);
  val=constrain(val,bas,haut);
  uint8_t buf[4]={0,0,(uint8_t)(val&255),(uint8_t)(val>>8)};
  return ecrire(0x06+4*S7_CH,buf,4);
}
inline bool individuel(int id,int val){int a[N]={-1,-1,-1,-1,-1,-1};a[id]=val;return trame(a);}
inline uint32_t empreinte(const Dossier& d){
  uint32_t h=2166136261u;auto p=(const uint8_t*)&d;
  for(size_t i=0;i<offsetof(Dossier,somme);++i){h^=p[i];h*=16777619u;}return h;
}
inline bool charger(){
  Dossier d{};Preferences f; if(!f.begin("oa-p09",true))return false;
  size_t n=f.getBytesLength("mesures")==sizeof(d)?f.getBytes("mesures",&d,sizeof(d)):0;f.end();
  if(n!=sizeof(d)||d.version!=MAGIC||d.periode!=PERIODE_NS||d.somme!=empreinte(d))return false;
  dossier=d;return true;
}
inline bool sauver(){
  dossier.version=MAGIC;dossier.periode=PERIODE_NS;dossier.somme=empreinte(dossier);
  Preferences f;if(!f.begin("oa-p09",false))return false;
  bool ok=f.putBytes("mesures",&dossier,sizeof(dossier))==sizeof(dossier);f.end();return ok;
}
inline bool trois(const Mesure& m){
  return m.u45>=PULSE_MIN && m.u135<=PULSE_MAX && m.u45<m.u90 && m.u90<m.u135 && ticks(m.u45)<ticks(m.u90) && ticks(m.u90)<ticks(m.u135);
}
inline float angleDe(const Mesure& m,float us){return 90.f+45.f*(us-m.u90)/(us<=m.u90?m.u90-m.u45:m.u135-m.u90);}
inline float usDe(const Mesure& m,float deg){return m.u90+(deg-90.f)*(deg<=90?m.u90-m.u45:m.u135-m.u90)/45.f;}
inline bool valide(const Mesure& m){
  return trois(m) && abs(m.sens)==1 && m.home>=usDe(m,47) && m.home<=usDe(m,133);
}
// Sur les deux sketches : ligne terminée par LF ou CR, arguments en minuscules.
struct Ligne {
  char texte[192];size_t n=0;bool deborde=false;
  bool lire(){
    while(Serial.available()){
      char c=Serial.read();
      if(c=='\n'||c=='\r'){
        if(deborde){deborde=false;n=0;Serial.println("ERR FORMAT");continue;}
        if(!n)continue;texte[n]=0;n=0;return true;
      }
      if((c<32 && c!='\t')||c>126) deborde=true; if(n+1<sizeof(texte)&&!deborde)texte[n++]=tolower((unsigned char)c);else deborde=true;
    }return false;
  }
};
inline int mots(char* s,char** v,int maxn){
  int n=0;char* ctx=nullptr;for(char* p=strtok_r(s," \t",&ctx);p;p=strtok_r(nullptr," \t",&ctx)){
    if(n==maxn)return -1;v[n++]=p;}return n;
}
inline bool entier(const char* s,int& x){
  char* fin;errno=0;long z=strtol(s,&fin,10);if(errno||fin==s||*fin||z < -100000||z>100000)return false;
  x=(int)z;return true;
}
}
