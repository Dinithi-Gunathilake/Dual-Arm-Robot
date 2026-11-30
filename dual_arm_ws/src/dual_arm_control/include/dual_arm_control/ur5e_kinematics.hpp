#ifndef DUAL_ARM_CONTROL__UR5E_KINEMATICS_HPP_
#define DUAL_ARM_CONTROL__UR5E_KINEMATICS_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <Eigen/Dense>

namespace dual_arm_control
{

// Exact UR5e FK + Damped Least-Squares Jacobian IK matching Webots UR5e.proto:
// At q = [0, 0, 0, 0, 0, 0], the arm extends horizontally along +X (into the bed),
// and shoulder_lift / elbow / wrist_1 rotate about +Y (negative angle pitches UP).
class UR5eKinematics
{
public:
  typedef Eigen::Matrix<double, 6, 1> Vector6d;
  typedef Eigen::Matrix<double, 6, 6> Matrix6d;

  static Eigen::Isometry3d makeTransform(
    double x, double y, double z,
    double roll, double pitch, double yaw)
  {
    Eigen::Isometry3d tf = Eigen::Isometry3d::Identity();
    tf.translation() = Eigen::Vector3d(x, y, z);
    Eigen::AngleAxisd rz(yaw,   Eigen::Vector3d::UnitZ());
    Eigen::AngleAxisd ry(pitch, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd rx(roll,  Eigen::Vector3d::UnitX());
    tf.linear() = (rz * ry * rx).toRotationMatrix();
    return tf;
  }

  static void forwardKinematics(
    const Vector6d & q,
    Eigen::Isometry3d & ee_pose,
    std::array<Eigen::Vector3d, 6> & joint_origins,
    std::array<Eigen::Vector3d, 6> & joint_axes)
  {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();

    // Joint 0: shoulder_pan_joint — at (0, 0, 0.1625), axis +Z
    T = T * makeTransform(0.0, 0.0, 0.1625, 0.0, 0.0, 0.0);
    joint_origins[0] = T.translation();
    joint_axes[0] = T.linear().col(2);
    T = T * Eigen::AngleAxisd(q(0), Eigen::Vector3d::UnitZ());

    // Joint 1: shoulder_lift_joint — at (0, 0.138, 0), axis +Y
    T = T * makeTransform(0.0, 0.138, 0.0, 0.0, 0.0, 0.0);
    joint_origins[1] = T.translation();
    joint_axes[1] = T.linear().col(1);
    T = T * Eigen::AngleAxisd(q(1), Eigen::Vector3d::UnitY());

    // Joint 2: elbow_joint — upper arm 0.425m along +X, offset -0.131 in Y, axis +Y
    T = T * makeTransform(0.425, -0.131, 0.0, 0.0, 0.0, 0.0);
    joint_origins[2] = T.translation();
    joint_axes[2] = T.linear().col(1);
    T = T * Eigen::AngleAxisd(q(2), Eigen::Vector3d::UnitY());

    // Joint 3: wrist_1_joint — forearm 0.3922m along +X, axis +Y
    T = T * makeTransform(0.3922, 0.0, 0.0, 0.0, 0.0, 0.0);
    joint_origins[3] = T.translation();
    joint_axes[3] = T.linear().col(1);
    T = T * Eigen::AngleAxisd(q(3), Eigen::Vector3d::UnitY());

    // Joint 4: wrist_2_joint — offset (0, 0.127, 0), axis +Z
    T = T * makeTransform(0.0, 0.127, 0.0, 0.0, 0.0, 0.0);
    joint_origins[4] = T.translation();
    joint_axes[4] = T.linear().col(2);
    T = T * Eigen::AngleAxisd(q(4), Eigen::Vector3d::UnitZ());

    // Joint 5: wrist_3_joint — offset (0, 0, -0.100), axis +Y
    T = T * makeTransform(0.0, 0.0, -0.100, 0.0, 0.0, 0.0);
    joint_origins[5] = T.translation();
    joint_axes[5] = T.linear().col(1);
    T = T * Eigen::AngleAxisd(q(5), Eigen::Vector3d::UnitY());

    // End-effector / tool flange offset
    ee_pose = T * makeTransform(0.0, 0.100, 0.0, 0.0, 0.0, 0.0);
  }

  static Matrix6d computeJacobian(
    const Eigen::Vector3d & ee_pos,
    const std::array<Eigen::Vector3d, 6> & joint_origins,
    const std::array<Eigen::Vector3d, 6> & joint_axes)
  {
    Matrix6d J;
    for (int i = 0; i < 6; ++i) {
      J.block<3, 1>(0, i) = joint_axes[i].cross(ee_pos - joint_origins[i]);
      J.block<3, 1>(3, i) = joint_axes[i];
    }
    return J;
  }

  static bool solveIK(
    const Eigen::Isometry3d & target_pose,
    const Vector6d & q_seed,
    Vector6d & q_out,
    double & final_pos_err,
    int max_iters = 150,
    double pos_tol = 1e-3,
    double rot_tol = 1e-2,
    double damping = 0.05,
    bool position_only = false)
  {
    q_out = q_seed;
    const Matrix6d I6 = Matrix6d::Identity();

    for (int iter = 0; iter < max_iters; ++iter) {
      Eigen::Isometry3d cur_pose;
      std::array<Eigen::Vector3d, 6> origins;
      std::array<Eigen::Vector3d, 6> axes;
      forwardKinematics(q_out, cur_pose, origins, axes);

      Eigen::Vector3d pos_err = target_pose.translation() - cur_pose.translation();
      final_pos_err = pos_err.norm();

      Eigen::Matrix3d R_err = target_pose.linear() * cur_pose.linear().transpose();
      Eigen::AngleAxisd aa(R_err);
      Eigen::Vector3d rot_err = aa.angle() * aa.axis();
      if (position_only) {
        rot_err.setZero();
      }

      if (final_pos_err < pos_tol && (position_only || rot_err.norm() < rot_tol)) {
        return true;
      }

      Vector6d err;
      err.head<3>() = pos_err;
      err.tail<3>() = rot_err;

      Matrix6d J = computeJacobian(cur_pose.translation(), origins, axes);
      Matrix6d JJt = J * J.transpose() + (damping * damping) * I6;
      Vector6d dq = J.transpose() * JJt.ldlt().solve(err);

      double max_dq = dq.cwiseAbs().maxCoeff();
      if (max_dq > 0.2) {
        dq *= (0.2 / max_dq);
      }

      q_out += dq;
      clampJoints(q_out);
    }

    Eigen::Isometry3d final_pose;
    std::array<Eigen::Vector3d, 6> origins;
    std::array<Eigen::Vector3d, 6> axes;
    forwardKinematics(q_out, final_pose, origins, axes);
    final_pos_err = (target_pose.translation() - final_pose.translation()).norm();
    return (final_pos_err < pos_tol * 5.0);
  }

  static void clampJoints(Vector6d & q)
  {
    const double two_pi = 2.0 * M_PI;
    for (int i = 0; i < 6; ++i) {
      const double lim = (i == 2) ? M_PI : two_pi;
      q(i) = std::max(-lim, std::min(lim, q(i)));
    }
  }
};

}  // namespace dual_arm_control

#endif  // DUAL_ARM_CONTROL__UR5E_KINEMATICS_HPP_
