#ifndef LINGTU_LEG_ODOMETRY_CORE_H_
#define LINGTU_LEG_ODOMETRY_CORE_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LT_LEG_OK                  0
#define LT_LEG_ERR_NULL_PTR       (-1)
#define LT_LEG_ERR_INVALID_MODEL  (-2)
#define LT_LEG_ERR_INVALID_JOINT  (-3)
#define LT_LEG_ERR_NONFINITE      (-4)

#define LT_LEG_CONTACT_UNKNOWN   0u
#define LT_LEG_CONTACT_SWING     1u
#define LT_LEG_CONTACT_STANCE    2u
#define LT_LEG_CONTACT_SLIPPING  3u

#define LT_LEG_STATUS_AVAILABLE       0u
#define LT_LEG_STATUS_UNKNOWN_CONTACT 1u
#define LT_LEG_STATUS_SWING           2u
#define LT_LEG_STATUS_SLIPPING        3u
#define LT_LEG_STATUS_UNALIGNED_TIME  4u
#define LT_LEG_STATUS_INVALID_TIME    5u
#define LT_LEG_STATUS_FUTURE_SAMPLE   6u
#define LT_LEG_STATUS_STALE_SAMPLE    7u
#define LT_LEG_STATUS_SAMPLE_SKEW     8u
#define LT_LEG_STATUS_INVALID_INPUT   9u

typedef struct LtLegRevoluteJoint {
  /* 4x4 homogeneous transform stored column-major (matches Eigen::Isometry3d::matrix().data()). */
  double parent_from_joint[16];
  double axis_joint[3];
} LtLegRevoluteJoint;

typedef struct LtLegContactObservation {
  const double *q_rad;
  size_t q_len;
  const double *dq_rps;
  size_t dq_len;
  double omega_body_rps[3];
  uint32_t contact;
  uint32_t timestamps_aligned;
  double joint_stamp_s;
  double gyro_stamp_s;
} LtLegContactObservation;

typedef struct LtLegEvaluationWindow {
  double query_stamp_s;
  double max_age_s;
  double max_skew_s;
} LtLegEvaluationWindow;

typedef struct LtLegContactVelocityOut {
  double measurement_stamp_s;
  double point_position_body[3];
  double velocity_at_origin_body_mps[3];
  double contact_velocity_residual_body_mps[3];
} LtLegContactVelocityOut;

/* Computes point position in body frame and 3 x joint_count column-major position Jacobian. */
int32_t lt_leg_forward_kinematics(
    const LtLegRevoluteJoint *joints,
    size_t joint_count,
    const double last_link_from_tip[16],
    const double *q_rad,
    size_t q_len,
    const double point_tip[3],
    double out_position_body[3],
    double *out_jacobian_col_major,
    size_t out_jacobian_len);

/* Evaluates stance no-slip contact velocity diagnostic; returns LT_LEG_STATUS_*. */
uint32_t lt_leg_evaluate_contact_velocity(
    const LtLegRevoluteJoint *joints,
    size_t joint_count,
    const double last_link_from_tip[16],
    const LtLegContactObservation *observation,
    const LtLegEvaluationWindow *window,
    const double point_tip[3],
    const double velocity_origin_body[3],
    const double predicted_velocity_body_mps[3],
    LtLegContactVelocityOut *out_measurement,
    double *out_jacobian_col_major,
    size_t out_jacobian_len);

const char *lt_leg_contact_velocity_status_name(uint32_t status);

#ifdef __cplusplus
}
#endif

#endif  /* LINGTU_LEG_ODOMETRY_CORE_H_ */
