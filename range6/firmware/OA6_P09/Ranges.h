#pragma once
namespace oa {
// X Y Z (mm), Roll Pitch Yaw (deg). Colonnes utilisateur, sans inférer leurs légendes.
constexpr double lower[3][6]={{-7.14,-7.09,-9.12,-6.92,-4.48,-3.04},{-7.70,-17.40,-16.70,-16.20,-7.40,-7.60},{-8.20,-18.40,-17.60,-17.10,-7.90,-8.10}};
constexpr double upper[3][6]={{2.94,7.09,7.84,6.92,2.90,3.04},{10.50,17.40,22.40,16.20,10.60,7.60},{11.30,18.40,23.60,17.10,11.30,8.10}};
static bool range6=false;
}
