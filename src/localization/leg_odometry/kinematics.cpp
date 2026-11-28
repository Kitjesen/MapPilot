#include "kinematics.hpp"

#include "lingtu_leg_odometry_core.h"

#include <cstring>
#include <stdexcept>
#include <utility>
#include <vector>

namespace lingtu::localization::leg_odometry {
namespace {

std::vector<LtLegRevoluteJoint> packJoints(const LegChain& chain) {
  std::vector<LtLegRevoluteJoint> packed;
  packed.reserve(chain.joints.size());
  for (const auto& joint : chain.joints) {
    LtLegRevoluteJoint raw{};
    std::memcpy(raw.parent_from_joint, joint.parent_from_joint.matrix().data(),
                sizeof(raw.parent_from_joint));
    raw.axis_joint[0] = joint.axis_joint.x();
    raw.axis_joint[1] = joint.axis_joint.y();
    raw.axis_joint[2] = joint.axis_joint.z();
    packed.push_back(raw);
  }
  return packed;
}

uint32_t toCContact(ContactState contact) noexcept {
  switch (contact) {
    case ContactState::Unknown: return LT_LEG_CONTACT_UNKNOWN;
    case ContactState::Swing: return LT_LEG_CONTACT_SWING;
    case ContactState::Stance: return LT_LEG_CONTACT_STANCE;
    case ContactState::Slipping: return LT_LEG_CONTACT_SLIPPING;
  }
  return LT_LEG_CONTACT_UNKNOWN;
}

uint32_t toCStatus(ContactVelocityStatus status) noexcept {
  switch (status) {
    case ContactVelocityStatus::Available: return LT_LEG_STATUS_AVAILABLE;
    case ContactVelocityStatus::UnknownContact: return LT_LEG_STATUS_UNKNOWN_CONTACT;
    case ContactVelocityStatus::Swing: return LT_LEG_STATUS_SWING;
    case ContactVelocityStatus::Slipping: return LT_LEG_STATUS_SLIPPING;
    case ContactVelocityStatus::UnalignedTime: return LT_LEG_STATUS_UNALIGNED_TIME;
    case ContactVelocityStatus::InvalidTime: return LT_LEG_STATUS_INVALID_TIME;
    case ContactVelocityStatus::FutureSample: return LT_LEG_STATUS_FUTURE_SAMPLE;
    case ContactVelocityStatus::StaleSample: return LT_LEG_STATUS_STALE_SAMPLE;
    case ContactVelocityStatus::SampleSkew: return LT_LEG_STATUS_SAMPLE_SKEW;
    case ContactVelocityStatus::InvalidInput: return LT_LEG_STATUS_INVALID_INPUT;
  }
  return LT_LEG_STATUS_INVALID_INPUT;
}

ContactVelocityStatus fromCStatus(uint32_t status) noexcept {
  switch (status) {
    case LT_LEG_STATUS_AVAILABLE: return ContactVelocityStatus::Available;
    case LT_LEG_STATUS_UNKNOWN_CONTACT: return ContactVelocityStatus::UnknownContact;
    case LT_LEG_STATUS_SWING: return ContactVelocityStatus::Swing;
    case LT_LEG_STATUS_SLIPPING: return ContactVelocityStatus::Slipping;
    case LT_LEG_STATUS_UNALIGNED_TIME: return ContactVelocityStatus::UnalignedTime;
    case LT_LEG_STATUS_INVALID_TIME: return ContactVelocityStatus::InvalidTime;
    case LT_LEG_STATUS_FUTURE_SAMPLE: return ContactVelocityStatus::FutureSample;
    case LT_LEG_STATUS_STALE_SAMPLE: return ContactVelocityStatus::StaleSample;
    case LT_LEG_STATUS_SAMPLE_SKEW: return ContactVelocityStatus::SampleSkew;
    case LT_LEG_STATUS_INVALID_INPUT: return ContactVelocityStatus::InvalidInput;
    default: return ContactVelocityStatus::InvalidInput;
  }
}

}  // namespace

Kinematics forwardKinematics(const LegChain& chain, const Eigen::VectorXd& q_rad,
                            const Eigen::Vector3d& point_tip) {
  const auto joints = packJoints(chain);
  const double tip_point[3] = {point_tip.x(), point_tip.y(), point_tip.z()};

  Kinematics result;
  result.position_jacobian_body.resize(3, static_cast<Eigen::Index>(joints.size()));
  double pos_out[3] = {0.0, 0.0, 0.0};

  const int32_t rc = lt_leg_forward_kinematics(
      joints.empty() ? nullptr : joints.data(),
      joints.size(),
      chain.last_link_from_tip.matrix().data(),
      q_rad.size() == 0 ? nullptr : q_rad.data(),
      static_cast<size_t>(q_rad.size()),
      tip_point,
      pos_out,
      joints.empty() ? nullptr : result.position_jacobian_body.data(),
      joints.size() * 3U);

  if (rc == LT_LEG_ERR_INVALID_MODEL) {
    throw std::invalid_argument("invalid leg model or joint position");
  }
  if (rc == LT_LEG_ERR_INVALID_JOINT) {
    throw std::invalid_argument("invalid revolute joint transform or axis");
  }
  if (rc == LT_LEG_ERR_NONFINITE) {
    throw std::invalid_argument("nonfinite leg kinematics");
  }
  if (rc != LT_LEG_OK) {
    throw std::invalid_argument("invalid leg kinematics input");
  }

  result.point_position_body = Eigen::Vector3d(pos_out[0], pos_out[1], pos_out[2]);
  return result;
}

const char* contactVelocityStatusName(ContactVelocityStatus status) noexcept {
  return lt_leg_contact_velocity_status_name(toCStatus(status));
}

ContactVelocityResult evaluateContactVelocity(
    const LegChain& chain, const ContactObservation& observation,
    const EvaluationWindow& window, const Eigen::Vector3d& point_tip,
    const Eigen::Vector3d& velocity_origin_body,
    const Eigen::Vector3d& predicted_velocity_body_mps) {
  const auto joints = packJoints(chain);
  LtLegContactObservation raw_obs{};
  raw_obs.q_rad = observation.q_rad.size() == 0 ? nullptr : observation.q_rad.data();
  raw_obs.q_len = static_cast<size_t>(observation.q_rad.size());
  raw_obs.dq_rps = observation.dq_rps.size() == 0 ? nullptr : observation.dq_rps.data();
  raw_obs.dq_len = static_cast<size_t>(observation.dq_rps.size());
  raw_obs.omega_body_rps[0] = observation.unbiased_angular_velocity_body_rps.x();
  raw_obs.omega_body_rps[1] = observation.unbiased_angular_velocity_body_rps.y();
  raw_obs.omega_body_rps[2] = observation.unbiased_angular_velocity_body_rps.z();
  raw_obs.contact = toCContact(observation.contact);
  raw_obs.timestamps_aligned = observation.timestamps_aligned ? 1U : 0U;
  raw_obs.joint_stamp_s = observation.joint_stamp_s;
  raw_obs.gyro_stamp_s = observation.gyro_stamp_s;

  const LtLegEvaluationWindow raw_window{
      window.query_stamp_s, window.max_age_s, window.max_skew_s};
  const double tip_point[3] = {point_tip.x(), point_tip.y(), point_tip.z()};
  const double origin[3] = {
      velocity_origin_body.x(), velocity_origin_body.y(), velocity_origin_body.z()};
  const double predicted[3] = {
      predicted_velocity_body_mps.x(), predicted_velocity_body_mps.y(),
      predicted_velocity_body_mps.z()};

  LtLegContactVelocityOut raw_out{};
  Eigen::Matrix<double, 3, Eigen::Dynamic> jacobian(3, static_cast<Eigen::Index>(joints.size()));

  const uint32_t status_code = lt_leg_evaluate_contact_velocity(
      joints.empty() ? nullptr : joints.data(),
      joints.size(),
      chain.last_link_from_tip.matrix().data(),
      &raw_obs,
      &raw_window,
      tip_point,
      origin,
      predicted,
      &raw_out,
      joints.empty() ? nullptr : jacobian.data(),
      joints.size() * 3U);

  const auto status = fromCStatus(status_code);
  if (status != ContactVelocityStatus::Available) {
    return {status, std::nullopt};
  }

  ContactVelocity value;
  value.measurement_stamp_s = raw_out.measurement_stamp_s;
  value.kinematics.point_position_body = Eigen::Vector3d(
      raw_out.point_position_body[0], raw_out.point_position_body[1],
      raw_out.point_position_body[2]);
  value.kinematics.position_jacobian_body = std::move(jacobian);
  value.velocity_at_origin_body_mps = Eigen::Vector3d(
      raw_out.velocity_at_origin_body_mps[0], raw_out.velocity_at_origin_body_mps[1],
      raw_out.velocity_at_origin_body_mps[2]);
  value.contact_velocity_residual_body_mps = Eigen::Vector3d(
      raw_out.contact_velocity_residual_body_mps[0],
      raw_out.contact_velocity_residual_body_mps[1],
      raw_out.contact_velocity_residual_body_mps[2]);
  return {ContactVelocityStatus::Available, std::move(value)};
}

}  // namespace lingtu::localization::leg_odometry
