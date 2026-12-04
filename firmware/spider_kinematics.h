#ifndef SPIDER_KINEMATICS_H
#define SPIDER_KINEMATICS_H

/* Single-precision 29-DOF kinematics for MCU porting (STM32H7/F4 FPU).
   Matches lib/kinematics.py, lib/frames.py, lib/body_controller.py, and
   MorphController.differential in lib/morph_controller.py. No malloc. */

#include <stdint.h>

#define SPIDER_NUM_LEGS 6u
#define SPIDER_NUM_JOINTS 3u
#define SPIDER_NUM_WHEELS 4u

#define SPIDER_LEG_FL 0u
#define SPIDER_LEG_ML 1u
#define SPIDER_LEG_RL 2u
#define SPIDER_LEG_FR 3u
#define SPIDER_LEG_MR 4u
#define SPIDER_LEG_RR 5u

typedef enum spider_ik_status {
    SPIDER_IK_OK = 0,
    SPIDER_IK_BAD_INPUT = 1,
    SPIDER_IK_HIP_EXCLUSION = 2,
    SPIDER_IK_UNREACHABLE = 3,
    SPIDER_IK_JOINT_LIMIT = 4,
    SPIDER_IK_ANKLE_LIMIT = 5
} spider_ik_status_t;

typedef struct spider_kinematics_cfg {
    float hip_x_m;
    float hip_y_m;
    float middle_hip_y_m;
    float coxa_m;
    float femur_m;
    float tibia_m;
    float foot_pad_z_m;
    float foot_radius_m;
    float stance_radius_m;
    float stance_height_m;
    float crawl_stance_height_m;
    float joint_min_rad[SPIDER_NUM_JOINTS];
    float joint_max_rad[SPIDER_NUM_JOINTS];
    float ankle_min_rad;
    float ankle_max_rad;
    float wheel_radius_m;
    float wheel_track_m;
    float wheel_max_rad_s;
    float fold_hip_pitch_rad;
    float fold_knee_pitch_rad;
    float fold_hip_yaw_sweep_rad;
} spider_kinematics_cfg_t;

/* Populate default geometry matching config.json + config_morph.json. */
void spider_kinematics_default(spider_kinematics_cfg_t *cfg);

/* Mounting point (hx, hy) and base yaw (rad) for leg 0..5. */
int spider_leg_mount(unsigned leg, const spider_kinematics_cfg_t *cfg,
                     float *hx_m, float *hy_m, float *base_yaw_rad);

/* Neutral stance foot position in body frame: [hx+x, hy+y, -stance_height]. */
int spider_leg_neutral(unsigned leg, const spider_kinematics_cfg_t *cfg,
                       float out_body_xyz[3]);

/* Rigid transforms (+X forward, +Y left, +Z up; R = Rz * Ry * Rx). */
void spider_rotate_2d(float x, float y, float angle_rad, float *ox, float *oy);
void spider_rotate_rpy(const float point[3], const float rpy_rad[3], float out[3]);
void spider_unrotate_rpy(const float point[3], const float rpy_rad[3], float out[3]);
void spider_to_local(const float body_pt[3], const float pos[3],
                     const float rpy_rad[3], float out_world[3]);
void spider_to_body(const float world_pt[3], const float pos[3],
                    const float rpy_rad[3], float out_body[3]);

/* Convert a body-frame point into the hip-aligned local frame of leg 0..5. */
int spider_body_to_leg(const float body_pt[3], unsigned leg,
                       const spider_kinematics_cfg_t *cfg, float out_leg[3]);

/* 3-DOF leg-local forward kinematics from [yaw, pitch, knee] (rad). */
void spider_leg_forward(const float q_rad[3], float coxa_m, float femur_m,
                        float tibia_m, float out_leg[3]);

/* Foot sole (sole != 0) or ankle origin (sole == 0) in body frame. */
int spider_foot_body(unsigned leg, const float q_rad[3], float ankle_rad,
                     float roll_rad, float suspension_m, int sole,
                     const spider_kinematics_cfg_t *cfg, float out_body[3]);

/* Analytical 3-DOF leg inverse kinematics in the leg-local frame. */
spider_ik_status_t spider_leg_inverse(const float leg_pt[3],
                                      const spider_kinematics_cfg_t *cfg,
                                      float suspension_m,
                                      float out_q_rad[3]);

/* Whole-body 6-leg pose solver (world feet + body pose -> 18 leg + 6 ankle rad).
   normals_world may be NULL to assume flat ground normal [0, 0, 1] for all legs.
   suspensions_m may be NULL to assume zero suspension travel. */
spider_ik_status_t spider_pose_solve_6legs(
    const float feet_world[SPIDER_NUM_LEGS][3],
    const float normals_world[SPIDER_NUM_LEGS][3],
    const float suspensions_m[SPIDER_NUM_LEGS],
    const float body_pos[3],
    const float body_rpy_rad[3],
    const spider_kinematics_cfg_t *cfg,
    float out_q_rad[SPIDER_NUM_LEGS][SPIDER_NUM_JOINTS],
    float out_ankle_rad[SPIDER_NUM_LEGS]);

/* Folded leg joint targets used in WHEEL_ROVER mode. */
void spider_fold_targets(const spider_kinematics_cfg_t *cfg,
                         float out_q_rad[SPIDER_NUM_LEGS][SPIDER_NUM_JOINTS]);

/* 4-wheel differential drive wheel angular velocities (rad/s). */
void spider_wheel_differential(float vx_m_s, float wz_rad_s,
                               const spider_kinematics_cfg_t *cfg,
                               float *out_left_rad_s, float *out_right_rad_s);

#endif
