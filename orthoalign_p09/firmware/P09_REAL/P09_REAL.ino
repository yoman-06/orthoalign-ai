#include <Arduino.h>
#include "Path.h"
using namespace banc;
Ligne inputP09;
double cur[6]={},srcP[6],dstP[6];
int indexP=0;
int lastPWM[6]={};
bool known=false,running=false,fault=false;
unsigned long lastFrame=0,lastBeat=0;
void reportP(const char* s){
 Serial.print(s);
 for(int i=0;i<6;i++)Serial.printf(" %.4f",cur[i]);
 Serial.println();
}
void freezeP(const char* s){
 running=false;fault=true;Serial.println(s);
}
void commandP(){
 char* a[9];int n=mots(inputP09.texte,a,9);
 if(n<1)return;
 if(!strcmp(a[0],"stop")){freezeP("ERR STOP");return;}
 if(n==1&&!strcmp(a[0],"ping")){lastBeat=millis();return;}
 if(n==1&&!strcmp(a[0],"id")){Serial.println(fault?"P09 FAULT":!known?"P09 NVS":actif?"P09 ACTIVE":"P09 READY");return;}
 if(fault||!known||!pret||arret()){Serial.println("ERR INTERLOCK");return;}
 if(running){Serial.println("ERR BUSY");return;}
 if(n==1&&!strcmp(a[0],"arm")&&!actif){
 int frame[6];
 if(oa::encode(cur,frame)||!trame(frame)||!ouvrir()){freezeP("ERR ARM");return;}
 memcpy(lastPWM,frame,sizeof(frame));lastBeat=millis();reportP("DONE");return;}
 if(n!=7||strcmp(a[0],"move")||!actif){Serial.println("ERR COMMAND");return;}
 for(int i=0;i<6;i++){
 char* tail;dstP[i]=strtod(a[i+1],&tail);
 if(*tail||!isfinite(dstP[i])){Serial.println("ERR FORMAT");return;}srcP[i]=cur[i];}
 const char* err=oa::check(srcP,dstP);
 if(err){Serial.printf("ERR %s\n",err);return;}
 indexP=0;lastBeat=lastFrame=millis();running=true;Serial.println("ACK");
}
void setup(){
 Serial.begin(115200);lancer();known=charger()&&oa::match();
 Serial.println("P09 BOOT");
}
void loop(){
 if(arret()||!pret){if(!fault)freezeP("ERR AU_I2C");couper();}
 if(running&&millis()-lastBeat>800)freezeP("ERR WATCHDOG");
 if(inputP09.lire())commandP();
 if(running&&millis()-lastFrame>=20){
 lastFrame=millis();int frame[6];double p[6];oa::interp(srcP,dstP,++indexP,p);
 if(oa::encode(p,frame)){freezeP("ERR FRAME");return;}
 for(int i=0;i<6;i++){
   if(abs(frame[i]-lastPWM[i])>10){freezeP("ERR STEP");return;}
 }
 if(!trame(frame)){freezeP("ERR FRAME");return;}
 memcpy(lastPWM,frame,sizeof(frame));
 memcpy(cur,p,sizeof(cur));
 if(indexP>=oa::steps){running=false;reportP("DONE");}
 else if(indexP%5==0)reportP("POS");
 }
}
