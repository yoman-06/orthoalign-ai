#include "check.cpp"
void cmd(const char*s){strcpy(inputP09.texte,s);commandP();}
void finish(){for(int i=1;i<=100;i++){now+=20;if(i%9==0)cmd("ping");loop();}assert(!running&&!fault);}
void rail(int a){
 while(railAngle!=a){
 char s[20];sprintf(s,"rail %d",railAngle+(railAngle<a?5:-5));cmd(s);assert(railMoving);
 for(int k=0;k<5;k++){now+=66;loop();}assert(!railMoving&&!fault);}
}
int main(){
 lancer();seed();known=oa::match();cmd("zyx");assert(zyxMode);cmd("limit 120");cmd("arm");assert(liveS7&&actif);
 cmd("move 0 20 0 0 0 0");assert(running && dstP[1]==10);finish();
 cmd("rail 175");assert(!railMoving);
 cmd("move 0 0 0 0 0 0");finish();rail(145);
 cmd("move 0 1 0 0 0 0");assert(running);finish();
 rail(120);cmd("move 0 0 0 0 0 0");assert(!running);
 cmd("trim 0 1 0.3 0 0 0");assert(running);finish();
 cmd("trim 0 0.5 0.3 0 0 0");assert(running);finish();
 cmd("trim 0.5 0.5 0.3 0 0 0");assert(running);finish();
 cmd("trim 0 0.5 0.3 0 0 0");assert(running);finish();
 cmd("trim -0.1 0.5 0.3 0 0 0");assert(!running);
 cmd("trim 0 0 0 0 0 0");assert(!running);
 cmd("trim 0 0.5 0.8 0 0 0");assert(!running);
 cmd("trim 0 0.5 0.3 0 0 0.1");assert(!running);
 rail(180);
 cmd("move 0 0 0 0 0 0");finish();cmd("move 0 0 0 7.79 0 0");assert(running);finish();
 cmd("stop");assert(fault);
 return 0;
}
