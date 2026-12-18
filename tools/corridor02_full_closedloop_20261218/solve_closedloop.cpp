#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace gtsam;

struct Loop {
  int p, c;
  Pose3 z;
};

struct Arm {
  std::string name;
  std::string loop_file;
  bool use_cauchy;
  double cauchy_scale;
  double loop_var;
};

std::vector<Pose3> loadOdom(const std::string& path) {
  std::ifstream in(path);
  std::vector<Pose3> poses;
  double vals[12];
  while (in >> vals[0]) {
    for (int i = 1; i < 12; ++i) in >> vals[i];
    Matrix4 M = Matrix4::Identity();
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 4; ++j) M(i, j) = vals[i * 4 + j];
    poses.emplace_back(M);
  }
  return poses;
}

std::vector<Loop> loadLoops(const std::string& path) {
  std::ifstream in(path);
  int n = 0;
  in >> n;
  std::vector<Loop> loops;
  for (int k = 0; k < n; ++k) {
    int p, c;
    in >> p >> c;
    Matrix4 M;
    for (int i = 0; i < 4; ++i)
      for (int j = 0; j < 4; ++j) in >> M(i, j);
    loops.push_back({p, c, Pose3(M)});
  }
  return loops;
}

int main() {
  auto raw = loadOdom("/out/odom_poses.txt");
  int N = static_cast<int>(raw.size());
  if (N != 279) throw std::runtime_error("Unexpected keyframe count: " + std::to_string(N));

  ISAM2Params params;
  params.relinearizeThreshold = 0.01;
  params.relinearizeSkip = 1;

  auto prior = noiseModel::Diagonal::Variances(Vector6::Constant(1e-12));
  Vector6 ov;
  ov << 1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-4;
  auto odom = noiseModel::Diagonal::Variances(ov);

  std::vector<Arm> arms = {
      {"sys1_exton_orig_backend", "/out/loops_orig51.txt", true, 1.0, 0.5},
      {"sys3a_exton_r1_c10_v005", "/out/loops_r1.txt", true, 10.0, 0.05},
      {"sys3b_exton_r1r2_c10_v005", "/out/loops_r1_r2.txt", true, 10.0, 0.05},
      {"sys3c_exton_r1r2_c10_v001", "/out/loops_r1_r2.txt", true, 10.0, 0.01},
  };

  for (const auto& arm : arms) {
    auto loops = loadLoops(arm.loop_file);
    auto base = noiseModel::Diagonal::Variances(Vector6::Constant(arm.loop_var));
    SharedNoiseModel lmodel =
        arm.use_cauchy
            ? SharedNoiseModel(noiseModel::Robust::Create(
                  noiseModel::mEstimator::Cauchy::Create(arm.cauchy_scale), base))
            : SharedNoiseModel(base);

    ISAM2 isam(params);
    for (int k = 0; k < N; ++k) {
      NonlinearFactorGraph g;
      Values init;
      if (k == 0)
        g.add(PriorFactor<Pose3>(0, raw[0], prior));
      else
        g.add(BetweenFactor<Pose3>(k - 1, k, raw[k - 1].between(raw[k]), odom));
      init.insert(k, raw[k]);
      for (const auto& l : loops) {
        if (l.c == k) g.add(BetweenFactor<Pose3>(l.p, l.c, l.z, lmodel));
      }
      isam.update(g, init);
      isam.update();
    }
    // Extra relinearization pass for full convergence
    isam.update();
    auto est = isam.calculateEstimate();

    std::ofstream out("/out/poses-" + arm.name + ".txt");
    out << std::setprecision(17);
    for (int k = 0; k < N; ++k) {
      Matrix4 M = est.at<Pose3>(k).matrix();
      for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 4; ++j) out << M(i, j) << " ";
      out << "\n";
    }
    std::cout << "Solved " << arm.name << " with " << loops.size() << " loops.\n";
  }
  return 0;
}
