#pragma once
#include <cmath>
#include <cstdint>
#include <stdexcept>

// Observation eligibility only. Called AFTER the original nearest-neighbor search.
// Does not remove scan points or change scan time, deskew, voxelization or map API.
class ObservationRangePolicy {
 public:
  double max_m=0;
  int64_t target_begin_ns=0;
  void configure(double meters,int64_t target) {
    if(!std::isfinite(meters)||meters<0||!std::isfinite(meters*meters)||target<0)
      throw std::invalid_argument("Invalid observation range/target timestamp");
    max_m=meters;target_begin_ns=target;
  }
  bool active(double begin_s) const {
    return max_m>0 && (target_begin_ns==0 || std::llabs(int64_t(std::llround(begin_s*1e9))-target_begin_ns)<=1000);
  }
  bool reject(double x,double y,double z,double begin_s) const {
    return active(begin_s) && x*x+y*y+z*z>max_m*max_m;
  }
};
