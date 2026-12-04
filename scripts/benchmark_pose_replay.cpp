// Binary finite-window replay of the existing PoseKF, without ROS or velocity observations.
#include "predictor/Pose-KF.hpp"
#include <iostream>
#include <cstdint>
int main(int argc, char **argv) {
  std::int64_t n,h,k;
  std::cin.read(reinterpret_cast<char*>(&n),8);
  std::cin.read(reinterpret_cast<char*>(&h),8);
  std::cin.read(reinterpret_cast<char*>(&k),8);
  if(!std::cin || n<1 || h<2 || k<1) return 2;
  predictor::PoseKFSettings s;
  s.gravity=9.8;
  s.process_variance=argc>1?std::stod(argv[1]):.001;
  s.measurement_variance=.15*.15;
  for(std::int64_t i=0;i<n;++i) {
    predictor::PoseKF model(s, !(argc>2 && std::string(argv[2])=="kf"));
    for(std::int64_t j=0;j<h;++j) {
      double x[7]; std::cin.read(reinterpret_cast<char*>(x),sizeof(x));
      if(!std::cin) return 3;
      predictor::Observation o;
      o.timestamp=j*.02; o.position={x[0],x[1],x[2]};
      o.orientation=Eigen::Quaterniond(x[3],x[4],x[5],x[6]); model.update(o);
    }
    for(const auto &p:model.predict(.1,static_cast<int>(k))) {
      double v[3]={p.x(),p.y(),p.z()};
      std::cout.write(reinterpret_cast<const char*>(v),sizeof(v));
    }
  }
  return std::cout?0:4;
}
