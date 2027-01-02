/*
 * Tianle Wang 2026 Dec 30
 * Manifold math head only
 * SO(3) Exp, exp, Log, log, boxplus, boxminus, Jr, Jl
 */
#include <iostream>
#include "./manifold_math.hpp"


// g++ ./test.cpp -I /usr/include/eigen3/ -o test
using namespace SO3;
int main() {
    // Passed
    V3D vec (0.5, 0.6, 0.7);
    V3D vec2(0, 3.14159 / 2, 0);
    std::cout << hat(vec) << std::endl;
    std::cout << Exp(vec) << std::endl;
    std::cout << Log(Exp(vec)) << std::endl;

    std::cout << "mat2" << Exp(vec2)<< std::endl;
    std::cout << Exp(vec2) * V3D(1, 0, 0) << std::endl;
    return 0;
}
