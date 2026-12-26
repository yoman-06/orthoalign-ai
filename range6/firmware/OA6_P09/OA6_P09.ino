#include <Arduino.h>
#ifdef ARDUINO
#include <Adafruit_PWMServoDriver.h>
#endif
#include "Path.h"
#include "Combo.h"
#include "Live.h"
bool liveS7=false;
bool zyxMode=false,fastMode=false;
int frameStride=1;
bool inCombo=false;
using namespace banc;
Ligne inputP09;
// CH6 only. Rail et plateau séquencés. Limite S7 mesurée à fournir avant armement automatique.
constexpr int RAIL_CH=6;
bool railMode=false,railMoving=false;
int floorS7=180;
int railAngle=-1,railGoal=-1;
int railTicks(int deg){int v=ticks(500.f+1900.f*deg/180.f);return v>491?491:(v<211?211:v);}
double cur[6]={},srcP[6],dstP[6];
int indexP=0;
int lastPWM[6]={};
bool known=false,running=false,fault=false;
unsigned long lastFrame=0,lastBeat=0;
// Serial Monitor only. "s7" reads register state. "debug off" disables
// extra lines in manual home mode only. No unsolicited Jetson messages.
bool s7Verbose=true;
bool s7ReadByte(uint8_t reg,uint8_t &value){
  Wire.beginTransmission(PCA);
  Wire.write(reg);
  int rc=Wire.endTransmission(false);
  if(rc!=0 || Wire.requestFrom((uint8_t)PCA,(size_t)1)!=1 || !Wire.available()){

    return false;
  }
  value=(uint8_t)Wire.read();
  return true;
}
// Vérification des registres du PCA uniquement. Aucune mesure de position.
bool verifyS7(int deg){
  if(!pret || arret() || (actif && digitalRead(OE)!=LOW)) return false;
  const uint8_t addr[]={0,1,0xfe,0x1e,0x1f,0x20,0x21};
  static_assert(RAIL_CH==6,"CH6 requis");
  uint8_t data[7]={};
  for(int i=0;i<7;i++) if(!s7ReadByte(addr[i],data[i]) || arret())return false;
  return (data[0]&0x70)==0x20 && (data[1]&0x1f)==4 && data[2]==121 &&
         data[3]==0 && data[4]==0 && (data[5]+256*data[6])==railTicks(deg);
}
bool railWrite(int deg){
  if(!pret||arret()||deg<120||deg>180)return false;
  if(driverS7.setPWM(RAIL_CH,0,railTicks(deg))!=0)return false;
  return verifyS7(deg);
}
void s7Report(){
  if(running||railMoving){Serial.println("S7 BUSY");return;}
  arret();
  Serial.printf("S7 OA6-P09 CH=%d PCA=0x%02X NVS=%d READY=%d ACTIVE=%d OE_GPIO=%d AU_GPIO=%d LATCH=%d FAULT=%d\n",
     RAIL_CH,(unsigned)PCA,(int)known,(int)pret,(int)actif,digitalRead(OE),digitalRead(AU),(int)coupe,(int)fault);
  uint8_t regs[]={0x00,0x01,0xfe,0x06+4*RAIL_CH,0x07+4*RAIL_CH,0x08+4*RAIL_CH,0x09+4*RAIL_CH};
  uint8_t b[7]={};
  for(int i=0;i<7;i++){
    if(!s7ReadByte(regs[i],b[i])){Serial.println("S7 I2C_READ_ERROR");return;}
    arret();
  }
  int on=b[3]+256*(b[4]&15),off=b[5]+256*(b[6]&15);
  int fullOn=(b[4]>>4)&1,fullOff=(b[6]>>4)&1;
  bool modeOK=(b[0]&0x70)==0x20 && (b[1]&0x1f)==4 && b[2]==121;
  Serial.printf("S7 MODE1=0x%02X MODE2=0x%02X PRE=%d CONFIG=%s\n",
    (unsigned)b[0],(unsigned)b[1],(int)b[2],modeOK?"OK":"CHECK");
  int expected=railAngle<0?-1:railTicks(railAngle);
  bool same=on==0 && off==expected && !fullOn && !fullOff;
  const char *status=expected<0?(fullOff?"IDLE_OFF":"CHECK_IDLE"):(same?"MATCH":"MISMATCH");
  Serial.printf("S7 CMD=%d EXPECT=%d ON=%d OFF=%d FULL_ON=%d FULL_OFF=%d REG=%s\n",
    railAngle,expected,on,off,fullOn,fullOff,status);
}
void s7Trace(){
  if(s7Verbose && railMode)s7Report();
}

void reportP(const char* s){
 Serial.print(s);
 for(int i=0;i<6;i++)Serial.printf(" %.4f",cur[i]);
 for(int v:lastPWM)Serial.printf(" %d",v);
 Serial.printf(" %d",railTicks(railAngle));
 Serial.println();
}
void freezeP(const char* s){
 running=false;inCombo=false;railMoving=false;fault=true;Serial.println(s);
}
void commandP(){
 char* a[9];int n=mots(inputP09.texte,a,9);
 if(n<1)return;
 if(!strcmp(a[0],"stop")){freezeP("ERR STOP");return;}
 if(n==1&&!strcmp(a[0],"ping")){lastBeat=millis();return;}
 if(n==1&&!strcmp(a[0],"id")){Serial.println(!pret?"OA6 I2C":arret()?"OA6 AU":fault?"OA6 FAULT":!known?"OA6 NVS":railMode?"OA6 RAIL":actif?"OA6 ACTIVE":"OA6 READY");return;}
 if(n==1&&!strcmp(a[0],"s7")){s7Report();return;}
 if(n==2&&!strcmp(a[0],"debug")&&(!actif||railMode)&&!running&&!railMoving){
   if(!strcmp(a[1],"on"))s7Verbose=true;
   else if(!strcmp(a[1],"off"))s7Verbose=false;
   else {Serial.println("ERR DEBUG");return;}
   Serial.println(s7Verbose?"S7 DEBUG ON":"S7 DEBUG OFF");return;
 }
 if(fault||!known||!pret||arret()){Serial.println("ERR INTERLOCK");return;}
 if(running||railMoving){Serial.println("ERR BUSY");return;}

 if(n==1&&!strcmp(a[0],"range6")&&!actif&&!railMode){oa::range6=true;fastMode=true;zyxMode=false;liveS7=true;Serial.println("RANGE6 120");return;}
 if(n==1&&!strcmp(a[0],"fast5")&&!actif&&!railMode){oa::range6=false;fastMode=true;zyxMode=false;liveS7=true;Serial.println("FAST5 120");return;}
 if(n==1&&!strcmp(a[0],"zyx")&&!actif&&!railMode){oa::range6=false;fastMode=false;zyxMode=true;liveS7=true;Serial.println("ZYX 120");return;}
 if(n==1&&!strcmp(a[0],"live")&&!actif){oa::range6=false;fastMode=false;zyxMode=false;liveS7=true;Serial.println("LIVE S7");return;}
 if(n==1&&!strcmp(a[0],"pwm")&&actif){
   if(!verifyS7(railAngle)){freezeP("ERR S7_VERIFY");return;}
   Serial.print("PWM");
   for(int v:lastPWM)Serial.printf(" %d",v);
   Serial.printf(" %d\n",railTicks(railAngle));return;
 }
 if(n==2&&!strcmp(a[0],"limit")&&!actif){
    int d;if(!entier(a[1],d)||d<120||d>=180){Serial.println("ERR LIMIT");return;}
    floorS7=d;Serial.printf("LIMIT %d\n",d);return;
 }
 if(n==1&&!strcmp(a[0],"arm")&&floorS7==180){Serial.println("ERR LIMIT");return;}
 if(n==1&&!strcmp(a[0],"home")&&!actif){railMode=true;floorS7=120;}
 if(n==1&&(!strcmp(a[0],"arm")||!strcmp(a[0],"home"))&&!actif){
    int frame[6];railAngle=railGoal=180;
    if(oa::encode(cur,frame)||!trame(frame)){couper();freezeP("ERR ARM");return;}
    if(!railWrite(180)||!ouvrir()||!verifyS7(180)){couper();freezeP("ERR S7_ARM");return;}
    memcpy(lastPWM,frame,sizeof(frame));lastBeat=millis();reportP("DONE");s7Trace();return;
 }
 if(actif&&((railMode&&n==1)||(!railMode&&n==2&&!strcmp(a[0],"rail")))){
   int d;
   // Autoriser le retrait du rail, contrôler la proximité de HOME avant l'approche.
   const double nearQ[]={.4,.35,.3,.45,.15,.15};
   if(!entier(a[n-1],d)){Serial.println("ERR ANGLE");return;}
   if(d<railAngle && liveS7 && !oa::space(cur,d)){Serial.println("ERR GAP");return;}
   if(d<railAngle && !liveS7){
     for(int i=0;i<6;i++)if(fabs(cur[i])>nearQ[i]){Serial.println("ERR HOME");return;}
     if(cur[0]<0){Serial.println("ERR GAP");return;}
   }
   if(d<floorS7||d>180||abs(d-railAngle)>5){Serial.println("ERR RAIL_STEP");return;}
   if(!verifyS7(railAngle)){freezeP("ERR S7_VERIFY");return;}
   if(d==railAngle){Serial.printf("RAIL %d\n",d);return;}
   railGoal=d;railMoving=true;lastFrame=lastBeat=millis();return;
 }
 if(actif && !verifyS7(railAngle)){freezeP("ERR S7_VERIFY");return;}
 bool fine=n==7&&!strcmp(a[0],"step5")&&fastMode&&actif&&liveS7&&railAngle==120;
 bool trim=(n==7&&!strcmp(a[0],"trim")&&zyxMode&&actif&&liveS7&&railAngle==120);
 if(railMode||(!fine&&!trim&&(liveS7?railAngle<145:railAngle!=180))){Serial.println("ERR PARK");return;}
 if(n==1&&!strcmp(a[0],"combo")&&actif&&!liveS7){
   for(int i=0;i<6;i++)if(fabs(cur[i])>0.00001){Serial.println("ERR HOME");return;}
   int prev[6];memcpy(prev,lastPWM,sizeof(prev));
   for(int k=0;k<=dance::steps;k++){
     int frame[6];double p[6];
     if(arret()||!pret){couper();freezeP("ERR AU_I2C");return;}
     if(!dance::frame(k,p,frame,prev)){Serial.println("ERR COMBO");return;}
     memcpy(prev,frame,sizeof(prev));
   }
   inCombo=true;indexP=0;lastBeat=lastFrame=millis();running=true;Serial.println("ACK");return;
 }
 if(n!=7||(!fine&&!trim&&strcmp(a[0],"move"))||!actif){Serial.println("ERR COMMAND");return;}
 for(int i=0;i<6;i++){
 char* tail;dstP[i]=strtod(a[i+1],&tail);
 if(tail==a[i+1]||*tail||!isfinite(dstP[i])){Serial.println("ERR FORMAT");return;}srcP[i]=cur[i];}
 double fraction=1;
 const char* err=fine?oa::routeLive(srcP,dstP,railAngle,false,true):trim?oa::routeLive(srcP,dstP,railAngle,true):liveS7?oa::project(srcP,dstP,fraction,railAngle):oa::check(srcP,dstP);
 if(arret()||!pret){freezeP("ERR AU_I2C");return;}
 if(!err&&fraction<1){
   Serial.printf("SAT %.8f",fraction);
   for(double x:dstP)Serial.printf(" %.4f",x);
   Serial.println();
 }
 if(err){Serial.printf("ERR %s\n",err);return;}
 frameStride=fine?oa::strideFor(srcP,dstP,lastPWM):1;
 if(!frameStride){Serial.println("ERR SPEED");return;}
 if(arret()||!pret){freezeP("ERR AU_I2C");return;}
 indexP=0;lastBeat=lastFrame=millis();running=true;Serial.println("ACK");
}
void setup(){
 Serial.begin(115200);lancer();known=charger()&&oa::match();
 Serial.println("P09 BOOT");
}
void loop(){
 if(arret()||!pret){if(!fault)freezeP("ERR AU_I2C");couper();}
 if((running||(railMoving&&!railMode))&&millis()-lastBeat>800)freezeP("ERR WATCHDOG");
 if(inputP09.lire())commandP();
 if(railMoving&&millis()-lastFrame>=65){
   lastFrame=millis();
   int nextAngle=railAngle+(railGoal>railAngle)-(railGoal<railAngle);
   if(!railWrite(nextAngle)){freezeP("ERR S7_WRITE_VERIFY");return;}
   railAngle=nextAngle;
   if(railAngle==railGoal){railMoving=false;Serial.printf("RAIL %d\n",railAngle);s7Trace();}
 }
 if(running&&millis()-lastFrame>=20){
 lastFrame=millis();int frame[6];double p[6];
 indexP+=(inCombo?1:frameStride);
 if(inCombo){
   if(!actif||railAngle!=180||!dance::frame(indexP,p,frame,lastPWM)){freezeP("ERR COMBO");return;}
 }else{
   oa::interp(srcP,dstP,indexP,p);
   if(oa::encode(p,frame)){freezeP("ERR FRAME");return;}
 }
 for(int i=0;i<6;i++){
   if(abs(frame[i]-lastPWM[i])>10){freezeP("ERR STEP");return;}
 }
 if(!trame(frame)){freezeP("ERR FRAME");return;}
 memcpy(lastPWM,frame,sizeof(frame));
 memcpy(cur,p,sizeof(cur));
 if(indexP>=(inCombo?dance::steps:oa::steps)){running=false;inCombo=false;if(!verifyS7(railAngle)){freezeP("ERR S7_VERIFY");return;}reportP("DONE");}
 else if(indexP%5==0)reportP("POS");
 }
}
