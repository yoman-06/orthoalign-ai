#include "OA6_P09.ino"
#include <cassert>
#include <algorithm>
int main(){
 for(int i=0;i<6;i++){auto r=oa::ref[i];dossier.s[i]={(short)r[0],(short)r[1],(short)r[2],(short)r[3],(short)r[4]};}
 assert(oa::match());
 double q[6]={};int prev[6],f[6];assert(!oa::encode(q,prev)); for(int k=0;k<=dance::steps;k++){assert(dance::frame(k,q,f,prev));memcpy(prev,f,sizeof(f));}for(double v:q)assert(v==0);
 double p[6];
 while(scanf("%lf%lf%lf%lf%lf%lf",p,p+1,p+2,p+3,p+4,p+5)==6){
 double z[6]={},x[6]={p[0]},lo=180,hi=0,gap=20,kappa=0;
 const double* points[]={z,x,p,x,z};
 bool ok=true;
 for(int j=0;j<4 && ok;j++){
 auto a=points[j],b=points[j+1];if(oa::check(a,b)){ok=false;break;}
 for(int k=0;k<=oa::steps;k++){
 double v[6];oa::interp(a,b,k,v);geo::Resultat rr{};
 if(!geo::calcul(v,rr)){ok=false;break;}
 kappa=fmax(kappa,rr.kappa);
 gap=fmin(gap,5+v[0]-.24*(fabs(v[4])+fabs(v[5]))-.91*(fabs(v[2])+1.8*fabs(v[4])+.21*fabs(v[3])));
 for(int i=0;i<6;i++){
 auto m=dossier.s[i];double angle=angleDe(m,m.home)+m.sens*rr.delta[i];
 lo=fmin(lo,angle);hi=fmax(hi,angle);
 }
 }}
 printf("%d %.5f %.5f %.5f %.5f\n",ok&&lo>49&&hi<131&&gap>3.0,lo,hi,gap,kappa);
 }
}
