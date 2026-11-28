const JOINT_NAMES: Record<string, string> = {
  FR_hip_joint: '右前髋',
  FR_thigh_joint: '右前大腿',
  FR_calf_joint: '右前小腿',
  FL_hip_joint: '左前髋',
  FL_thigh_joint: '左前大腿',
  FL_calf_joint: '左前小腿',
  RR_hip_joint: '右后髋',
  RR_thigh_joint: '右后大腿',
  RR_calf_joint: '右后小腿',
  RL_hip_joint: '左后髋',
  RL_thigh_joint: '左后大腿',
  RL_calf_joint: '左后小腿',
}

export function formatJointLabel(raw: string): string {
  return JOINT_NAMES[raw] ?? raw
}
