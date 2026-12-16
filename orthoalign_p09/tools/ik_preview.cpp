// Rejoue uniquement les équations du sketch, sans port série ni pilote de servos.
#include "../firmware/Test_6DOF_P09/Geometrie.h"
#include <cstdlib>
#include <iostream>
int main(int argc, char** argv) {
    if (argc != 7) {
        std::cerr << "ik_preview X_mm Y_mm Z_mm roll_deg pitch_deg yaw_deg" << std::endl;
        return 2;
    }
    double pose[6];
    for (int i=0; i<6; ++i) {
        char* end = nullptr;
        pose[i] = std::strtod(argv[i+1], &end);
        if (end == argv[i+1] || *end || !std::isfinite(pose[i])) return 2;
    }
    geo::Resultat result{};
    if (!geo::calcul(pose, result)) {
        std::cerr << "HOLD " << result.motif << std::endl;
        return 3;
    }
    std::cout << "Simulation IK seule. Trajectoire et collisions non validees." << std::endl;
    for (int i=0; i<6; ++i)
        std::cout << "S" << i << " " << result.delta[i] << " deg" << std::endl;
}
