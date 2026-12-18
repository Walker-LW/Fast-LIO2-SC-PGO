#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <tf/LinearMath/Matrix3x3.h>

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

using namespace gtsam;

struct Loop {
  int id, p, c;
  Pose3 z;
};

struct ArmSpec {
  std::string name;
  bool use_cauchy;
  double cauchy_scale;
  double loop_var;
};

Pose3 readMatrix(std::istream& in) {
  Matrix4 m;
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j) in >> m(i, j);
  if (!in) throw std::runtime_error("Invalid pose input");
  return Pose3(m);
}

int main() {
  double threshold, priorvar, rotvar, posvar, loopvar, scale;
  int skip;
  std::ifstream config("/ref/params.txt");
  config >> threshold >> skip >> priorvar >> rotvar >> posvar >> loopvar >> scale;
  if (!config) throw std::runtime_error("Missing graph parameters");

  ISAM2Params params;
  params.relinearizeThreshold = threshold;
  params.relinearizeSkip = skip;

  auto prior = noiseModel::Diagonal::Variances(Vector6::Constant(priorvar));
  Vector6 v;
  v << rotvar, rotvar, rotvar, posvar, posvar, posvar;
  auto odom = noiseModel::Diagonal::Variances(v);
  auto base_other = noiseModel::Diagonal::Variances(Vector6::Constant(loopvar));
  auto robust_other = noiseModel::Robust::Create(
      noiseModel::mEstimator::Cauchy::Create(scale), base_other);

  std::ifstream input("/ref/graph-input-odom.tum");
  double t, x, y, z, qx, qy, qz, qw, roll, pitch, yaw;
  std::vector<Pose3> raw;
  while (input >> t >> x >> y >> z >> qx >> qy >> qz >> qw) {
    tf::Matrix3x3(tf::Quaternion(qx, qy, qz, qw)).getRPY(roll, pitch, yaw);
    raw.emplace_back(Rot3::RzRyRx(roll, pitch, yaw), Point3(x, y, z));
  }
  if (raw.size() != 281) throw std::runtime_error("Missing vertices");

  // Arms: keep all other 64 loops (0..63) identical to historical B;
  // vary only factor 64 (verified window loop 10/259, using original online measurement).
  std::vector<ArmSpec> arms = {
      {"baseline_c1", true, scale, loopvar},
      {"cauchy_5", true, 5.0, loopvar},
      {"cauchy_20", true, 20.0, loopvar},
      {"gaussian_v05", false, 0.0, loopvar},
      {"gaussian_v005", false, 0.0, 0.05},
      {"gaussian_v001", false, 0.0, 0.01},
  };

  std::ofstream summary("/out/arm-metrics.csv");
  summary << std::setprecision(10);
  summary << "arm,use_cauchy,cauchy_scale,loop_var,f64_trans_err_m,f64_rot_err_deg,f64_whitened_norm,f64_weight,other64_median_trans_m\n";

  for (const auto& arm : arms) {
    SharedNoiseModel f64_model;
    auto f64_base = noiseModel::Diagonal::Variances(Vector6::Constant(arm.loop_var));
    if (arm.use_cauchy) {
      f64_model = noiseModel::Robust::Create(
          noiseModel::mEstimator::Cauchy::Create(arm.cauchy_scale), f64_base);
    } else {
      f64_model = f64_base;
    }

    ISAM2 isam(params);
    std::ifstream schedule("/ref/schedule.txt");
    int update, count, nloops, existing = 0, inserted = 0;
    std::vector<Loop> all_loops;

    while (schedule >> update >> count >> nloops) {
      NonlinearFactorGraph graph;
      Values init;
      std::map<int, Loop> slots;
      for (int i = 0; i < nloops; ++i) {
        int slot, id, p, c;
        schedule >> slot >> id >> p >> c;
        auto value = readMatrix(schedule);
        if (!slots.emplace(slot, Loop{id, p, c, value}).second)
          throw std::runtime_error("Repeated slot");
      }
      int next = existing;
      for (int k = 1; k <= count - existing + nloops; ++k) {
        if (slots.count(k)) {
          const auto& l = slots.at(k);
          auto model = (l.id == 64) ? f64_model : robust_other;
          graph.add(BetweenFactor<Pose3>(l.p, l.c, l.z, model));
          all_loops.push_back(l);
          ++inserted;
        } else {
          if (next >= count) throw std::runtime_error("Invalid order");
          if (next == 0)
            graph.add(PriorFactor<Pose3>(0, raw[0], prior));
          else
            graph.add(BetweenFactor<Pose3>(
                next - 1, next, raw[next - 1].between(raw[next]), odom));
          init.insert(next, raw[next]);
          ++next;
        }
      }
      if (next != count) throw std::runtime_error("Incomplete batch");
      isam.update(graph, init);
      isam.update();
      existing = count;
    }
    if (existing != 281 || inserted != 65)
      throw std::runtime_error("Final graph mismatch");

    auto est = isam.calculateEstimate();
    std::ofstream poses("/out/poses-" + arm.name + ".txt");
    poses << std::setprecision(17);
    for (int k = 0; k < existing; ++k) {
      Matrix4 m = est.at<Pose3>(k).matrix();
      for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 4; ++j) poses << m(i, j) << " ";
      poses << "\n";
    }

    // Compute final residuals for factor 64 and other 64 factors
    double f64_t = 0.0, f64_r = 0.0, f64_wn = 0.0, f64_w = 1.0;
    std::vector<double> other_t;
    for (const auto& l : all_loops) {
      auto model = (l.id == 64) ? f64_model : robust_other;
      BetweenFactor<Pose3> fac(l.p, l.c, l.z, model);
      Vector6 e = fac.unwhitenedError(est);
      double tn = e.tail<3>().norm();
      double rn = e.head<3>().norm() * 180.0 / M_PI;
      if (l.id == 64) {
        f64_t = tn;
        f64_r = rn;
        Vector6 w_err = f64_base->whiten(e);
        f64_wn = w_err.norm();
        if (arm.use_cauchy) {
          double ratio = f64_wn / arm.cauchy_scale;
          f64_w = 1.0 / (1.0 + ratio * ratio);
        } else {
          f64_w = 1.0;
        }
      } else {
        other_t.push_back(tn);
      }
    }
    std::sort(other_t.begin(), other_t.end());
    double med_other = other_t[other_t.size() / 2];
    summary << arm.name << "," << (arm.use_cauchy ? 1 : 0) << ","
            << arm.cauchy_scale << "," << arm.loop_var << "," << f64_t << ","
            << f64_r << "," << f64_wn << "," << f64_w << "," << med_other
            << "\n";
    std::cout << arm.name << ": f64_trans=" << f64_t << "m, f64_rot=" << f64_r
              << "deg, f64_w=" << f64_w << ", other64_med=" << med_other << "m\n";
  }
  return 0;
}
