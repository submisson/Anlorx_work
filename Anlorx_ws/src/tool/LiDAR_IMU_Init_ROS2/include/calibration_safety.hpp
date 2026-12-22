#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
namespace li_init_safety {
inline double clamp_progress(double p) {
    return std::isfinite(p) ? std::max(0.0, std::min(1.0, p)) : 0.0;
}
template<class Weight> std::array<int,3> axis_permutation(Weight w) {
    std::array<int,3> a{{0,1,2}}, best = a;
    double best_score = -std::numeric_limits<double>::infinity();
    do {
        const double score = w(0,a[0]) + w(1,a[1]) + w(2,a[2]);
        if (score > best_score) { best_score = score; best = a; }
    } while (std::next_permutation(a.begin(), a.end()));
    return best;
}
}
