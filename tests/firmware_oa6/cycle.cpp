#include "OA6_P09.ino"
#include <cassert>
void sendLine(const char *s){strcpy(inputP09.texte,s);commandP();}
int main(){
 setup();
 for(int i=0;i<6;i++){auto r=oa::ref[i];dossier.s[i]={(short)r[0],(short)r[1],(short)r[2],(short)r[3],(short)r[4]};}
 known=oa::match();assert(known&&pret);
 sendLine("limit 120");sendLine("arm");assert(actif&&!fault);
 sendLine("combo");assert(running&&inCombo);
 for(int k=1;k<=240;k++){now+=20;if(k%9==0)sendLine("ping");loop();assert(!fault);}
 assert(!running&&!inCombo);for(double x:cur)assert(x==0);
 sendLine("rail 175");for(int k=0;k<5;k++){now+=70;loop();}
 assert(railAngle==175);sendLine("combo");assert(!running);
 sendLine("rail 180");for(int k=0;k<5;k++){now+=70;loop();}
 assert(railAngle==180);sendLine("combo");assert(running);
 if(getenv("WATCH")){now+=801;loop();}else{sendLine("stop");}
 assert(!running&&fault);sendLine("combo");assert(!running);
}
