#pragma once
#include "Path.h"
namespace oa {
// S7, points mesurés sur ce montage. Estimation conservatrice par paliers.
inline bool space(const double*p,int a){
 if(a<120||a>180)return false;
 if(a==180)return true;
 if(p[0]<0||fabs(p[3])>.001)return false;
 double g=a>=160?11:a>=145?8:a>=135?6:a>=130?5:a>=125?3.5:3;
 return g-.24*(fabs(p[4])+fabs(p[5]))-.91*(fabs(p[2])+1.8*fabs(p[4]))>=2.45
     && fabs(p[1])<=(a>=145?5:2.5) && fabs(p[5])<=(a>=145?2:1.2);
}
inline const char* routeLive(const double*a,const double*b,int rail,bool trim=false,bool fine=false){
 if(fine){
   if(rail!=120||!space(a,rail)||!space(b,rail))return "PARK";
   const double cap[6]={1.2,1.2,.55,1.,.22,.60};
   double sum=0.;
   for(int j=0;j<6;j++){
     if(!isfinite(a[j])||!isfinite(b[j]))return "FORMAT";
     if(j==3 && (fabs(a[j])>.00001||fabs(b[j])>.00001))return "ROLL";
     double d=(b[j]-a[j])/cap[j];sum+=d*d;
   }
   if(sum<1e-10||sum>1.001)return "STEP5";
 }else if(trim){
   if(rail!=120 || !space(a,120) || !space(b,120))return "PARK";
   int changed=0;
   for(int j=0;j<6;j++){
     if(!isfinite(a[j])||!isfinite(b[j]))return "FORMAT";
     if(j>=3 && (fabs(a[j])>.00001 || fabs(b[j])>.00001))return "ROT";
     double d=b[j]-a[j];
     if(fabs(d)>.00001)changed++;
     if(fabs(d)>(j==2?.35001:.60001))return "TRIM_STEP";
   }
   if(changed!=1)return "TRIM_AXIS";
 }else if(rail<145) return "PARK";
 int last[6]={},out[6];double p[6];
 for(int k=0;k<=steps;k++){
  interp(a,b,k,p);
  if(!space(p,rail))return "GAP";
  auto err=encode(p,out);if(err)return err;
  if(5+p[0]-.24*(fabs(p[4])+fabs(p[5]))-.91*(fabs(p[2])+1.8*fabs(p[4])+.21*fabs(p[3]))<=3.)return "CLEARANCE";
  geo::Resultat r{};if(!geo::calcul(p,r))return "IK";
  for(int j=0;j<6;j++){
   auto m=banc::dossier.s[j]; double angle=banc::angleDe(m,m.home)+m.sens*r.delta[j];
   if(!(angle>49&&angle<131))return "ANGLE";
   if(k&&abs(out[j]-last[j])>10)return "STEP";
   last[j]=out[j];
  }
 }return nullptr;
}
inline const char *project(const double *start,double *goal,double &fraction,int rail=180){
  fraction=1;

  for(int j=0;j<6;j++)if(!isfinite(goal[j])||fabs(goal[j])>10000)return "FORMAT";
  const char *reason=routeLive(start,goal,rail);
  if(!reason)return nullptr;
  double bottom=0,top=1,trial[6];
  for(int i=0;i<23;i++){
    double mid=(bottom+top)*.5;
    for(int j=0;j<6;j++)trial[j]=round((start[j]+mid*(goal[j]-start[j]))*10000.)/10000.;
    if(routeLive(start,trial,rail))top=mid;
    else bottom=mid;
  }
  fraction=bottom;
  bool different=false;
  for(int j=0;j<6;j++){
    goal[j]=round((start[j]+bottom*(goal[j]-start[j]))*10000.)/10000.;
    if(fabs(start[j]-goal[j])>.00005)different=true;
  }
  if(!different)return "AT_LIMIT";
  return routeLive(start,goal,rail);
}
}

namespace oa {
// Sous-échantillonner uniquement sur la trajectoire déjà validée.
// Vérifier les incréments des trames réellement transmises.
inline int strideFor(const double*a,const double*b,const int*prev){
 int target[6],initial=4;
 if(encode(b,target))return 0;
 for(int j=0;j<6;j++)if(abs(target[j]-prev[j])>10)initial=2;
 for(int stride=initial;stride>=1;stride/=2){
   int last[6],out[6];memcpy(last,prev,sizeof(last));
   bool ok=true;
   for(int k=stride;k<=steps&&ok;k+=stride){
     double p[6];interp(a,b,k,p);
     if(encode(p,out))return 0;
     for(int j=0;j<6;j++){
       if(abs(out[j]-last[j])>2)ok=false;
       last[j]=out[j];
     }
   }
   if(ok)return stride;
 }
 return 0;
}
}
