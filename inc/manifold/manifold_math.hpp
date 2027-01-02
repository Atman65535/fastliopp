#include <Eigen/Core>

typedef Eigen::Matrix3f M3F;
typedef Eigen::Matrix3d M3D;
typedef Eigen::Vector3f V3F;
typedef Eigen::Vector3d V3D;

M3D hat( const V3D& vec) {
    M3D mat;
    mat << 0, -vec(2), vec(1),
        vec(2), 0, -vec(0),
        -vec(1), vec(0), 0;
    return mat;
}

// M3D hat( const V3D& vec) {
//     M3D mat;
//     mat << 0, -vec(0), vec(1),
//         vec(0), 0, -vec(2),
//         -vec(1), vec(2), 0;
//     return mat;
// }

V3D vee( const M3D& mat) {
    V3D vec;
    vec << mat(2, 1), mat(0, 2), mat(1, 0);
    return vec;
}

// V3D vee(M3D& mat) {
//     V3D vec;
//     vec << mat(1, 0), mat(0, 2), mat(2, 1);
//     return vec;
// }

namespace SO3 {
    M3D Exp(const V3D &vec) {
        float theta = vec.norm();
        V3D u = vec / theta;
        M3D u_hat = hat(u);
        return M3D::Identity() + std::sin(theta) * u_hat + (1 - std::cos(theta)) * u_hat * u_hat;
    }

    M3D exp( const M3D& mat ) {
        V3D omega = vee(mat);
        return Exp(omega);
    }

    V3D Log( const M3D& mat ) {
        float theta = std::acos((mat.trace() - 1) / 2);
        return theta * vee(mat - mat.transpose()) / (2 * std::sin(theta));
    }

    M3D right_jacobian( const V3D& vec) {
        float theta = vec.norm();
        M3D cross_vec = hat(vec);
        return M3D::Identity() - (1 - std::cos(theta)) / (theta * theta) * cross_vec + (theta - std::sin(theta)) / std::pow(theta, 3) * cross_vec * cross_vec;
    }
}
