#include "calibration_safety.hpp"
#include <cassert>
#include <limits>
#include <iostream>
int main() {
    using namespace li_init_safety;
    const auto equal = axis_permutation([](int, int){ return 1.0; });
    assert((equal == std::array<int,3>{{0,1,2}}));
    const auto perm = axis_permutation([](int i,int j){ return j == (i+1)%3 ? 1.0 : 0.0; });
    assert((perm == std::array<int,3>{{1,2,0}}));
    const auto ambiguous = axis_permutation([](int i,int){ return i==0 ? 1.0 : 0.0; });
    auto sorted = ambiguous;
    std::sort(sorted.begin(),sorted.end());
    assert((sorted == std::array<int,3>{{0,1,2}}));
    assert(clamp_progress(-0.1)==0 && clamp_progress(1.1)==1);
    assert(clamp_progress(std::numeric_limits<double>::quiet_NaN())==0);
    assert(clamp_progress(0.41)==0.41);
    std::cout << "calibration safety tests passed\n";
}
