#pragma once
#include "Ranges.h"
#include "Geometrie.h"
#include "Banc.h"
namespace oa {
constexpr int steps=100;
const int ref[6][5]={{1021,1573,2124,1757,-1},{1100,1646,2192,1464,1},{962,1506,2051,1688,-1},{1123,1658,2192,1480,1},{1001,1550,2100,1734,-1},{1001,1575,2148,1384,1}};
inline bool match(){
 for(int i=0;i<6;i++){
 auto m=banc::dossier.s[i];auto r=ref[i];
 if(!banc::valide(m)||m.u45!=r[0]||m.u90!=r[1]||m.u135!=r[2]||m.home!=r[3]||m.sens!=r[4])return false;
 }return true;
}
// Estimation conservatrice pour le montage nominal, à vérifier sur banc.
// Le bras effectif doit rester <= 100 mm et le rayon de coupe <= 11 mm.
inline bool clearance(const double *p){
 double tilt=fabs(p[4])+fabs(p[5]);
 double lateral=fabs(p[2])+1.8*fabs(p[4])+.21*fabs(p[3]);
 return 5+p[0]-.24*tilt-.91*lateral>=2.;
}
// Conversion du Test_6DOF fourni. Ne jamais écrire la NVS ici.
namespace conversion {
using namespace banc;
inline bool convertir(const geo::Resultat& r, int dest[], bool bavard) {
  for (int i = 0; i < N; i++) {
    const Mesure& m = dossier.s[i];

    if (!valide(m)) {
      if (bavard) Serial.printf("S%d : calibration incomplete.\n", i);
      return false;
    }

    float theta = angleDe(m, m.home) + m.sens * r.delta[i];
    float uCmd = usDe(m, theta);

    if (!isfinite(uCmd) || uCmd < 550.0f || uCmd > 2450.0f) {
      if (bavard) Serial.printf("S%d : garde PWM 550..2450 us.\n", i);
      return false;
    }

    dest[i] = ticks(uCmd);
    double u = dest[i] * PERIODE_US / 4096.0;

    if (u < 550.0 || u > 2450.0) {
      if (bavard) Serial.printf("S%d : garde quantification.\n", i);
      return false;
    }
  }
  return true;
}

}
inline const char* encode(const double *p,int *out){
 const double cap[]={7,10,10,8.2,3.3,3.3};
 for(int i=0;i<6;i++)if(!isfinite(p[i])||(range6 ? (p[i]<lower[2][i]||p[i]>upper[2][i]) : fabs(p[i])>cap[i])||p[i]>geo::AMP_PLUS[i]||p[i]<-geo::AMP_MOINS[i])return "LIMIT";
 if(p[0]<-2||!clearance(p))return "GAP";
 if(p[0]<0 && (fabs(p[1])>.65||fabs(p[2])>.4||fabs(p[3])>.01||fabs(p[4])>.18||fabs(p[5])>.4))return "AXIAL";
 geo::Resultat r{};
 if(!geo::calcul(p,r))return "IK";
 if(!conversion::convertir(r,out,false))return "PWM_CAL_QUANT";
 return nullptr;
}
inline void interp(const double*a,const double*b,int k,double*p){
 double t=k/double(steps);t=t*t*t*(10+t*(-15+6*t));
 for(int j=0;j<6;j++)p[j]=a[j]+(b[j]-a[j])*t;
}
inline const char* check(const double*a,const double*b){
 int last[6]={},out[6];double p[6];
 for(int k=0;k<=steps;k++){
 interp(a,b,k,p);auto err=encode(p,out);if(err)return err;
 for(int j=0;j<6;j++){if(k&&abs(out[j]-last[j])>10)return "STEP";last[j]=out[j];}
 }return nullptr;
}
}
