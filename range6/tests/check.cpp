#include "../firmware/OA6_P09/OA6_P09.ino"
#include <cassert>
void seed(){
 oa::range6=true;
 for(int i=0;i<6;i++){auto r=oa::ref[i];dossier.s[i]={(short)r[0],(short)r[1],(short)r[2],(short)r[3],(short)r[4]};}
 assert(oa::match());
}
extern "C" int route(const double *a,const double *b){seed();return oa::routeLive(a,b,180)==nullptr;}
extern "C" double project4(const double *a,double *b){
 seed();double k;return oa::project(a,b,k)?-1:k;
}
extern "C" int pathAt(const double*a,const double*b,int deg){seed();return !oa::routeLive(a,b,deg,false,deg==120);}
extern "C" int allowed(const double*a,int deg){return oa::space(a,deg);}

extern "C" int predictTicks(const double *q,int *out){seed();return oa::encode(q,out)==nullptr;}
