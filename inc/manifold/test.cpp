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

M3F hat(V3F& vec) {
    M3F mat;
    mat << 0, -vec(0), vec(1),
        vec(0), 0, -vec(2),
        -vec(1), vec(2), 0;
    return mat;
}

M3D hat(V3D& vec) {
    M3D mat;
    mat << 0, -vec(0), vec(1),
        vec(0), 0, -vec(2),
        -vec(1), vec(2), 0;
    return mat;
}

V3F vee(M3F& mat) {
    V3F vec;
    vec << mat(1, 0), mat(0, 2), mat(2, 1);
    return vec;
}

V3D vee(M3D& mat) {
    V3D vec;
    vec << mat(1, 0), mat(0, 2), mat(2, 1);
    return vec;
}

namespace SO3 {
    M3F Exp(V3F &vec) {
        float theta = vec.norm();
        V3F u = vec / theta;
        M3F u_hat = hat(u);
        return M3F::Identity() + std::sin(theta) * u_hat + (1 - std::cos(theta)) * u_hat * u_hat;
    }

    M3F exp(M3F& mat) {
        V3F omega = vee(mat);
        return Exp(omega);
    }

    V3F Log(M3F& mat) {
        
    }
}


int main() {


    
}
