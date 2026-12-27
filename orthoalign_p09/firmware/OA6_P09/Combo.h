#pragma once
#include "Path.h"
namespace dance {
constexpr int steps=240;
inline void sample(int k, double* p){
  if(k==0 || k==steps){for(int i=0;i<6;i++)p[i]=0;return;}
  const double u=6.283185307179586*k/steps;
  const double e=0.95*0.5*(1-cos(u)),s=sin(2*u),c=cos(2*u);
  p[0]=e*(1.65+.30*s);p[1]=e*9.2*c;p[2]=e*1.65*s;
  p[3]=e*5*sin(u);p[4]=e*.55*s;p[5]=e*1.15*c;
}
inline bool frame(int k,double* p,int* dest,const int* previous){
  sample(k,p);
  if(oa::encode(p,dest))return false;
  if(5+p[0]-.24*(fabs(p[4])+fabs(p[5]))-.91*(fabs(p[2])+1.8*fabs(p[4])+.21*fabs(p[3]))<=3)return false;
  geo::Resultat r{};
  if(!geo::calcul(p,r))return false;
  for(int i=0;i<6;i++){
    const auto& m=banc::dossier.s[i];
    double a=banc::angleDe(m,m.home)+m.sens*r.delta[i];
    if(!(a>49 && a<131) || abs(dest[i]-previous[i])>10)return false;
  }
  return true;
}
}
