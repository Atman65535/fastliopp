/*
 * Tianle Wang 2026 Dec 30
 * Manifold math head only
 * SO(3) Exp, exp, Log, log, boxplus, boxminus, Jr, Jl
 */
#include <iostream>
#include <Eigen/Core>

typedef Eigen::Matrix3f M3F;
typedef Eigen::Matrix3d M3D;
typedef Eigen::Vector3f V3F;
typedef Eigen::Vector3d V3D;

R3F 

namespace SO3 {
    V3F Exp(V3F &omega) {
        float theta = omega.norm();
        V3F u = omega / theta;
        M3D::Identity() + 
    }
}


int main() {


    
}
