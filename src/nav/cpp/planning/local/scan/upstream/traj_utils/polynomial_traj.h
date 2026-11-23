#ifndef _POLYNOMIAL_TRAJ_H
#define _POLYNOMIAL_TRAJ_H

// Ported from SCAN-Planner traj_utils/polynomial_traj.h at commit 348e8a5.
// ROS-free adaptation with local trajectory-statistics correctness fixes.
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Eigen>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <utility>
#include <vector>

namespace nav_kernel::local::scan::upstream {

using std::vector;

class PolynomialTraj
{
private:
  vector<double> times;       // time of each segment
  vector<vector<double>> cxs; // coefficient of x of each segment, from n-1 -> 0
  vector<vector<double>> cys; // coefficient of y of each segment
  vector<vector<double>> czs; // coefficient of z of each segment

  double time_sum{0.0};
  int num_seg{0};

  /* evaluation */
  vector<Eigen::Vector3d> traj_vec3d;
  double length{0.0};

  std::size_t findSegment(double &t) const
  {
    std::size_t idx = 0;
    while (idx + 1 < times.size() && times[idx] + 1e-4 < t)
    {
      t -= times[idx];
      ++idx;
    }
    return idx;
  }

  static Eigen::Vector3d evalPosSegment(const vector<double> &cx,
                                        const vector<double> &cy,
                                        const vector<double> &cz, double t)
  {
    double px = 0.0, py = 0.0, pz = 0.0;
    const std::size_t order = cx.size();
    for (std::size_t i = 0; i < order; ++i)
    {
      px = px * t + cx[i];
      py = py * t + cy[i];
      pz = pz * t + cz[i];
    }
    return Eigen::Vector3d(px, py, pz);
  }

  static Eigen::Vector3d evalVelSegment(const vector<double> &cx,
                                        const vector<double> &cy,
                                        const vector<double> &cz, double t)
  {
    double vx = 0.0, vy = 0.0, vz = 0.0;
    const int order = static_cast<int>(cx.size());
    for (int i = 0; i < order - 1; ++i)
    {
      const double w = static_cast<double>(order - 1 - i);
      vx = vx * t + w * cx[i];
      vy = vy * t + w * cy[i];
      vz = vz * t + w * cz[i];
    }
    return Eigen::Vector3d(vx, vy, vz);
  }

  static Eigen::Vector3d evalAccSegment(const vector<double> &cx,
                                        const vector<double> &cy,
                                        const vector<double> &cz, double t)
  {
    double ax = 0.0, ay = 0.0, az = 0.0;
    const int order = static_cast<int>(cx.size());
    for (int i = 0; i < order - 2; ++i)
    {
      const int deg = order - 1 - i;
      const double w = static_cast<double>(deg * (deg - 1));
      ax = ax * t + w * cx[i];
      ay = ay * t + w * cy[i];
      az = az * t + w * cz[i];
    }
    return Eigen::Vector3d(ax, ay, az);
  }

public:
  PolynomialTraj(/* args */)
  {
  }
  ~PolynomialTraj()
  {
  }

  void reset()
  {
    times.clear(), cxs.clear(), cys.clear(), czs.clear();
    time_sum = 0.0, num_seg = 0;
  }

  void addSegment(vector<double> cx, vector<double> cy, vector<double> cz, double t)
  {
    cxs.push_back(std::move(cx));
    cys.push_back(std::move(cy));
    czs.push_back(std::move(cz));
    times.push_back(t);
  }

  void init()
  {
    num_seg = static_cast<int>(times.size());
    time_sum = 0.0;
    for (std::size_t i = 0; i < times.size(); ++i)
    {
      time_sum += times[i];
    }
  }

  vector<double> getTimes() const
  {
    return times;
  }

  vector<vector<double>> getCoef(int axis) const
  {
    switch (axis)
    {
    case 0:
      return cxs;
    case 1:
      return cys;
    case 2:
      return czs;
    default:
      std::cout << "\033[31mIllegal axis!\033[0m" << std::endl;
    }

    vector<vector<double>> empty;
    return empty;
  }

  Eigen::Vector3d evaluate(double t) const
  {
    if (times.empty())
      return Eigen::Vector3d::Zero();
    const std::size_t idx = findSegment(t);
    return evalPosSegment(cxs[idx], cys[idx], czs[idx], t);
  }

  Eigen::Vector3d evaluateVel(double t) const
  {
    if (times.empty())
      return Eigen::Vector3d::Zero();
    const std::size_t idx = findSegment(t);
    return evalVelSegment(cxs[idx], cys[idx], czs[idx], t);
  }

  Eigen::Vector3d evaluateAcc(double t) const
  {
    if (times.empty())
      return Eigen::Vector3d::Zero();
    const std::size_t idx = findSegment(t);
    return evalAccSegment(cxs[idx], cys[idx], czs[idx], t);
  }

  /* for evaluating traj, should be called in sequence!!! */
  double getTimeSum() const
  {
    return this->time_sum;
  }

  vector<Eigen::Vector3d> getTraj()
  {
    double eval_t = 0.0;
    traj_vec3d.clear();
    if (time_sum > 0.0)
      traj_vec3d.reserve(static_cast<std::size_t>(time_sum / 0.01) + 2);
    while (eval_t < time_sum)
    {
      traj_vec3d.push_back(evaluate(eval_t));
      eval_t += 0.01;
    }
    return traj_vec3d;
  }

  double getLength()
  {
    length = 0.0;
    if (traj_vec3d.size() < 2)
      return length;

    Eigen::Vector3d p_l = traj_vec3d[0], p_n;
    for (std::size_t i = 1; i < traj_vec3d.size(); ++i)
    {
      p_n = traj_vec3d[i];
      length += (p_n - p_l).norm();
      p_l = p_n;
    }
    return length;
  }

  double getMeanVel() const
  {
    return length / time_sum;
  }

  double getAccCost() const
  {
    double cost = 0.0;
    for (std::size_t s = 0; s < times.size(); ++s)
    {
      const int order = static_cast<int>(cxs[s].size());
      for (int i = 2; i < order; ++i)
        for (int j = 2; j < order; ++j)
        {
          const int first = order - 1 - i;
          const int second = order - 1 - j;
          const double coefficient =
              cxs[s][first] * cxs[s][second] +
              cys[s][first] * cys[s][second] +
              czs[s][first] * czs[s][second];
          cost += coefficient * i * (i - 1) * j * (j - 1) *
                  std::pow(times[s], i + j - 3) / (i + j - 3);
        }
    }

    return cost;
  }

  double getJerk() const
  {
    double jerk = 0.0;
    for (std::size_t s = 0; s < times.size(); ++s)
    {
      const int order = static_cast<int>(cxs[s].size());
      const double ts = times[s];
      for (int i = 3; i < order; ++i)
      {
        const double fi = static_cast<double>(i * (i - 1) * (i - 2));
        const std::size_t first = static_cast<std::size_t>(order - 1 - i);
        for (int j = 3; j < order; ++j)
        {
          const double fj = static_cast<double>(j * (j - 1) * (j - 2));
          const std::size_t second = static_cast<std::size_t>(order - 1 - j);
          const double coefficient =
              cxs[s][first] * cxs[s][second] +
              cys[s][first] * cys[s][second] +
              czs[s][first] * czs[s][second];
          const int power = i + j - 5;
          jerk += coefficient * (fi * fj / static_cast<double>(power)) *
                  std::pow(ts, power);
        }
      }
    }

    return jerk;
  }

  void getMeanAndMaxVel(double &mean_v, double &max_v) const
  {
    int num = 0;
    mean_v = 0.0, max_v = -1.0;
    for (std::size_t s = 0; s < times.size(); ++s)
    {
      const double ts = times[s];
      double eval_t = 0.0;
      while (eval_t < ts)
      {
        const double vn = evalVelSegment(cxs[s], cys[s], czs[s], eval_t).norm();
        mean_v += vn;
        if (vn > max_v)
          max_v = vn;
        ++num;
        eval_t += 0.01;
      }
    }

    mean_v = mean_v / double(num);
  }

  void getMeanAndMaxAcc(double &mean_a, double &max_a) const
  {
    int num = 0;
    mean_a = 0.0, max_a = -1.0;
    for (std::size_t s = 0; s < times.size(); ++s)
    {
      const double ts = times[s];
      double eval_t = 0.0;
      while (eval_t < ts)
      {
        const double an = evalAccSegment(cxs[s], cys[s], czs[s], eval_t).norm();
        mean_a += an;
        if (an > max_a)
          max_a = an;
        ++num;
        eval_t += 0.01;
      }
    }

    mean_a = mean_a / double(num);
  }

  static PolynomialTraj minSnapTraj(const Eigen::MatrixXd &Pos, const Eigen::Vector3d &start_vel,
                                    const Eigen::Vector3d &end_vel, const Eigen::Vector3d &start_acc,
                                    const Eigen::Vector3d &end_acc, const Eigen::VectorXd &Time);

  static PolynomialTraj one_segment_traj_gen(const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                             const Eigen::Vector3d &end_pt, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc,
                                             double t);
};

}  // namespace nav_kernel::local::scan::upstream

#endif
