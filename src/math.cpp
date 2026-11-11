#include "devices.hpp" // IWYU pragma: keep


std::array<std::array<double, 3>, 3> multiply(const std::array<std::array<double, 3>, 3>& a, const std::array<std::array<double, 3>, 3>& b) {
    std::array<std::array<double, 3>, 3> result;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            result[i][j] = 0;
            for (int k = 0; k < 3; ++k) {
                result[i][j] += a[i][k] * b[k][j];
            }
        }
    }
    return result;
}
