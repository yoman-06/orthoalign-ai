#pragma once
#include <math.h>
namespace geo {
constexpr double RAD=0.017453292519943295, A=12., L=121.027, RP=60., RB=72., B=9., H=10., D0=-60.;
constexpr double AMP_PLUS[6]  = {11.3, 18.4, 23.6, 17.1, 11.3, 8.1};
constexpr double AMP_MOINS[6] = { 8.2, 18.4, 17.6, 17.1,  7.9, 8.1};
struct V {double x,y,z;
 V operator+(V p)const{return {x+p.x,y+p.y,z+p.z};}
 V operator-(V p)const{return {x-p.x,y-p.y,z-p.z};}
 V operator*(double k)const{return {k*x,k*y,k*z};}
 double dot(V p)const{return x*p.x+y*p.y+z*p.z;}
 V cross(V p)const{return {y*p.z-z*p.y,z*p.x-x*p.z,x*p.y-y*p.x};}
};
struct Jambe{V base,u,v,p;};
inline Jambe ancrages(int i){
 int m=(i%2==0)?1:-1;constexpr double centresPaires[3] = {150., 270., 30.};
 double milieu = centresPaires[i/2];
 double t=(milieu-m*15.)*RAD,f=(milieu-m*45.)*RAD;
 V rayon{0,cos(t),sin(t)},arbre{0,-m*sin(t),m*cos(t)};
 return {rayon*RB+arbre*B,{1,0,0},rayon*(-1),{-H,RP*cos(f),RP*sin(f)}};
}
inline double hauteur(){
 Jambe j=ancrages(0);V p=j.p-(j.base+j.v*(A*sin(D0*RAD)));
 return H+A*cos(D0*RAD)+sqrt(L*L-p.y*p.y-p.z*p.z);
}
inline V rotation(V v,const double pose[]){
 double r=-pose[3]*RAD,p=-pose[4]*RAD,w=pose[5]*RAD;
 V a{v.x,cos(r)*v.y-sin(r)*v.z,sin(r)*v.y+cos(r)*v.z};
 V b{cos(p)*a.x+sin(p)*a.z,a.y,-sin(p)*a.x+cos(p)*a.z};
 return {cos(w)*b.x-sin(w)*b.y,sin(w)*b.x+cos(w)*b.y,b.z};
}
// La norme de Frobenius fournit un majorant de kappa_2, avec moments divisés par Rp.
inline double condition(double j[6][6]){
 double g[6][12]={},n=0,inv=0;
 for(int i=0;i<6;++i){for(int k=0;k<6;++k){g[i][k]=j[i][k];n+=j[i][k]*j[i][k];}g[i][i+6]=1;}
 for(int c=0;c<6;++c){
   int pivot=c;for(int r=c+1;r<6;r++)if(fabs(g[r][c])>fabs(g[pivot][c]))pivot=r;
   if(fabs(g[pivot][c])<1e-10)return INFINITY;
   for(int k=0;k<12;k++){double tmp=g[c][k];g[c][k]=g[pivot][k];g[pivot][k]=tmp;}
   double div=g[c][c];for(double &item:g[c])item/=div;
   for(int r=0;r<6;r++)if(r!=c){double f=g[r][c];for(int k=0;k<12;k++)g[r][k]-=f*g[c][k];}
 }
 for(auto &row:g)for(int k=6;k<12;++k)inv+=row[k]*row[k];
 return sqrt(n*inv);
}
struct Resultat{double delta[6],longueur[6],jeu[6],kappa;int jambe;const char* motif;};
inline bool calcul(const double pose[],Resultat& out){
 out.motif="";double j[6][6];V tr{hauteur()-pose[0],-pose[1],pose[2]};
 for(int i=0;i<6;++i){out.jambe=i;Jambe l=ancrages(i);V bras=rotation(l.p,pose),p=tr+bras,d=p-l.base;
   double f=d.dot(l.v),e=d.x,ratio=(d.dot(d)+A*A-L*L)/(2*A*hypot(e,f));
   if(!isfinite(ratio)||fabs(ratio)>.985){out.motif="portee ou point mort";return false;}
   double alpha=atan2(f,e)-acos(ratio);
   out.delta[i]=atan2(sin(alpha-D0*RAD),cos(alpha-D0*RAD))/RAD;
   V rotule=l.base+(l.u*cos(alpha)+l.v*sin(alpha))*A;
   out.jeu[i]=90.5-6.5-hypot(rotule.y,rotule.z);
   //if(out.jeu[i]<=0){out.motif="carter P31/P32";return false;}
   V bielle=p-rotule;out.longueur[i]=sqrt(bielle.dot(bielle));
   if(fabs(out.longueur[i]-L)>1e-6){out.motif="fermeture bielle";return false;}
   V n=bielle*(1/L),moment=bras.cross(n)*(1/RP);
   j[i][0]=n.x;j[i][1]=n.y;j[i][2]=n.z;j[i][3]=moment.x;j[i][4]=moment.y;j[i][5]=moment.z;
 }
 out.jambe=-1;out.kappa=condition(j);
 if(!(out.kappa<=40)){out.motif="conditionnement du plateau";return false;}
 return true;
}
}
