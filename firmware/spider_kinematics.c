#include "spider_kinematics.h"

#include <math.h>
#include <stddef.h>

#define SPIDER_PI 3.14159265358979323846f
#define SPIDER_DEG2RAD (SPIDER_PI / 180.0f)

static float clampf(float v, float lo, float hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

void spider_kinematics_default(spider_kinematics_cfg_t *cfg) {
    if (!cfg) {
        return;
    }
    cfg->hip_x_m = 0.095f;
    cfg->hip_y_m = 0.055f;
    cfg->middle_hip_y_m = 0.070f;
    cfg->coxa_m = 0.040f;
    cfg->femur_m = 0.085f;
    cfg->tibia_m = 0.120f;
    cfg->foot_pad_z_m = 0.012f;
    cfg->foot_radius_m = 0.012f;
    cfg->stance_radius_m = 0.130f;
    cfg->stance_height_m = 0.105f;
    cfg->crawl_stance_height_m = 0.072f;
    cfg->joint_min_rad[0] = -60.0f * SPIDER_DEG2RAD;
    cfg->joint_max_rad[0] = 60.0f * SPIDER_DEG2RAD;
    cfg->joint_min_rad[1] = -90.0f * SPIDER_DEG2RAD;
    cfg->joint_max_rad[1] = 90.0f * SPIDER_DEG2RAD;
    cfg->joint_min_rad[2] = 0.0f;
    cfg->joint_max_rad[2] = 165.0f * SPIDER_DEG2RAD;
    cfg->ankle_min_rad = -2.9f;
    cfg->ankle_max_rad = 1.3f;
    cfg->wheel_radius_m = 0.020f;
    cfg->wheel_track_m = 0.100f;
    cfg->wheel_max_rad_s = 50.0f;
    cfg->fold_hip_pitch_rad = -1.25f;
    cfg->fold_knee_pitch_rad = 1.95f;
    cfg->fold_hip_yaw_sweep_rad = 0.25f;
}

int spider_leg_mount(unsigned leg, const spider_kinematics_cfg_t *cfg,
                     float *hx_m, float *hy_m, float *base_yaw_rad) {
    float hx = 0.0f;
    float hy = 0.0f;
    float yaw = 0.0f;
    if (!cfg || leg >= SPIDER_NUM_LEGS) {
        return 0;
    }
    switch (leg) {
    case SPIDER_LEG_FL:
        hx = cfg->hip_x_m;
        hy = cfg->hip_y_m;
        yaw = 0.25f * SPIDER_PI;
        break;
    case SPIDER_LEG_ML:
        hx = 0.0f;
        hy = cfg->middle_hip_y_m;
        yaw = 0.50f * SPIDER_PI;
        break;
    case SPIDER_LEG_RL:
        hx = -cfg->hip_x_m;
        hy = cfg->hip_y_m;
        yaw = 0.75f * SPIDER_PI;
        break;
    case SPIDER_LEG_FR:
        hx = cfg->hip_x_m;
        hy = -cfg->hip_y_m;
        yaw = -0.25f * SPIDER_PI;
        break;
    case SPIDER_LEG_MR:
        hx = 0.0f;
        hy = -cfg->middle_hip_y_m;
        yaw = -0.50f * SPIDER_PI;
        break;
    case SPIDER_LEG_RR:
        hx = -cfg->hip_x_m;
        hy = -cfg->hip_y_m;
        yaw = -0.75f * SPIDER_PI;
        break;
    default:
        return 0;
    }
    if (hx_m) {
        *hx_m = hx;
    }
    if (hy_m) {
        *hy_m = hy;
    }
    if (base_yaw_rad) {
        *base_yaw_rad = yaw;
    }
    return 1;
}

void spider_rotate_2d(float x, float y, float angle_rad, float *ox, float *oy) {
    float c = cosf(angle_rad);
    float s = sinf(angle_rad);
    float rx = c * x - s * y;
    float ry = s * x + c * y;
    if (ox) {
        *ox = rx;
    }
    if (oy) {
        *oy = ry;
    }
}

void spider_rotate_rpy(const float point[3], const float rpy_rad[3], float out[3]) {
    float x = point[0];
    float y = point[1];
    float z = point[2];
    float cr = cosf(rpy_rad[0]);
    float sr = sinf(rpy_rad[0]);
    float cp = cosf(rpy_rad[1]);
    float sp = sinf(rpy_rad[1]);
    float y1 = cr * y - sr * z;
    float z1 = sr * y + cr * z;
    float x2 = cp * x + sp * z1;
    float z2 = -sp * x + cp * z1;
    float x3 = 0.0f;
    float y3 = 0.0f;
    spider_rotate_2d(x2, y1, rpy_rad[2], &x3, &y3);
    out[0] = x3;
    out[1] = y3;
    out[2] = z2;
}

void spider_unrotate_rpy(const float point[3], const float rpy_rad[3], float out[3]) {
    float x = point[0];
    float y = point[1];
    float z = point[2];
    float x1 = 0.0f;
    float y1 = 0.0f;
    float cp = cosf(rpy_rad[1]);
    float sp = sinf(rpy_rad[1]);
    float cr = cosf(rpy_rad[0]);
    float sr = sinf(rpy_rad[0]);
    float x2;
    float z1;
    spider_rotate_2d(x, y, -rpy_rad[2], &x1, &y1);
    x2 = cp * x1 - sp * z;
    z1 = sp * x1 + cp * z;
    out[0] = x2;
    out[1] = cr * y1 + sr * z1;
    out[2] = -sr * y1 + cr * z1;
}

void spider_to_local(const float body_pt[3], const float pos[3],
                     const float rpy_rad[3], float out_world[3]) {
    float rot[3];
    spider_rotate_rpy(body_pt, rpy_rad, rot);
    out_world[0] = rot[0] + pos[0];
    out_world[1] = rot[1] + pos[1];
    out_world[2] = rot[2] + pos[2];
}

void spider_to_body(const float world_pt[3], const float pos[3],
                    const float rpy_rad[3], float out_body[3]) {
    float diff[3];
    diff[0] = world_pt[0] - pos[0];
    diff[1] = world_pt[1] - pos[1];
    diff[2] = world_pt[2] - pos[2];
    spider_unrotate_rpy(diff, rpy_rad, out_body);
}

int spider_leg_neutral(unsigned leg, const spider_kinematics_cfg_t *cfg,
                       float out_body_xyz[3]) {
    float hx = 0.0f;
    float hy = 0.0f;
    float yaw = 0.0f;
    float dx = 0.0f;
    float dy = 0.0f;
    if (!out_body_xyz || !spider_leg_mount(leg, cfg, &hx, &hy, &yaw)) {
        return 0;
    }
    spider_rotate_2d(cfg->stance_radius_m, 0.0f, yaw, &dx, &dy);
    out_body_xyz[0] = hx + dx;
    out_body_xyz[1] = hy + dy;
    out_body_xyz[2] = -cfg->stance_height_m;
    return 1;
}

int spider_body_to_leg(const float body_pt[3], unsigned leg,
                       const spider_kinematics_cfg_t *cfg, float out_leg[3]) {
    float hx = 0.0f;
    float hy = 0.0f;
    float yaw = 0.0f;
    float lx = 0.0f;
    float ly = 0.0f;
    if (!body_pt || !out_leg || !spider_leg_mount(leg, cfg, &hx, &hy, &yaw)) {
        return 0;
    }
    spider_rotate_2d(body_pt[0] - hx, body_pt[1] - hy, -yaw, &lx, &ly);
    out_leg[0] = lx;
    out_leg[1] = ly;
    out_leg[2] = body_pt[2];
    return 1;
}

void spider_leg_forward(const float q_rad[3], float coxa_m, float femur_m,
                        float tibia_m, float out_leg[3]) {
    float yaw = q_rad[0];
    float pitch = q_rad[1];
    float knee = q_rad[2];
    float pk = pitch + knee;
    float r = coxa_m + femur_m * cosf(pitch) + tibia_m * cosf(pk);
    out_leg[0] = r * cosf(yaw);
    out_leg[1] = r * sinf(yaw);
    out_leg[2] = -femur_m * sinf(pitch) - tibia_m * sinf(pk);
}

int spider_foot_body(unsigned leg, const float q_rad[3], float ankle_rad,
                     float roll_rad, float suspension_m, int sole,
                     const spider_kinematics_cfg_t *cfg, float out_body[3]) {
    float hx = 0.0f;
    float hy = 0.0f;
    float base_yaw = 0.0f;
    float p[3];
    float bx = 0.0f;
    float by = 0.0f;
    if (!q_rad || !out_body || !spider_leg_mount(leg, cfg, &hx, &hy, &base_yaw)) {
        return 0;
    }
    spider_leg_forward(q_rad, cfg->coxa_m, cfg->femur_m,
                       cfg->tibia_m + suspension_m, p);
    if (sole) {
        float pad[3];
        float tip_rpy[3];
        float tip[3];
        float dx = 0.0f;
        float dy = 0.0f;
        pad[0] = 0.0f;
        pad[1] = 0.0f;
        pad[2] = -cfg->foot_pad_z_m;
        tip_rpy[0] = roll_rad;
        tip_rpy[1] = q_rad[1] + q_rad[2] + ankle_rad;
        tip_rpy[2] = 0.0f;
        spider_rotate_rpy(pad, tip_rpy, tip);
        spider_rotate_2d(tip[0], tip[1], q_rad[0], &dx, &dy);
        p[0] += dx;
        p[1] += dy;
        p[2] += tip[2];
    }
    spider_rotate_2d(p[0], p[1], base_yaw, &bx, &by);
    out_body[0] = bx + hx;
    out_body[1] = by + hy;
    out_body[2] = p[2];
    return 1;
}

spider_ik_status_t spider_leg_inverse(const float leg_pt[3],
                                      const spider_kinematics_cfg_t *cfg,
                                      float suspension_m,
                                      float out_q_rad[3]) {
    float x;
    float y;
    float z;
    float coxa;
    float femur;
    float tibia;
    float radius;
    float r;
    float denom;
    float cosine;
    float knee;
    float pitch;
    float q[3];
    unsigned j;
    if (!leg_pt || !cfg || !out_q_rad) {
        return SPIDER_IK_BAD_INPUT;
    }
    x = leg_pt[0];
    y = leg_pt[1];
    z = leg_pt[2];
    if (!isfinite(x) || !isfinite(y) || !isfinite(z) || !isfinite(suspension_m)) {
        return SPIDER_IK_BAD_INPUT;
    }
    coxa = cfg->coxa_m;
    femur = cfg->femur_m;
    tibia = cfg->tibia_m + suspension_m;
    if (femur <= 1e-6f || tibia <= 1e-6f) {
        return SPIDER_IK_BAD_INPUT;
    }
    radius = hypotf(x, y);
    if (radius < coxa + 1e-6f) {
        return SPIDER_IK_HIP_EXCLUSION;
    }
    r = radius - coxa;
    denom = 2.0f * femur * tibia;
    cosine = (r * r + z * z - femur * femur - tibia * tibia) / denom;
    if (cosine < -1.0f - 1e-5f || cosine > 1.0f + 1e-5f) {
        return SPIDER_IK_UNREACHABLE;
    }
    knee = acosf(clampf(cosine, -1.0f, 1.0f));
    pitch = atan2f(-z, r) - atan2f(tibia * sinf(knee), femur + tibia * cosf(knee));
    q[0] = atan2f(y, x);
    q[1] = pitch;
    q[2] = knee;
    for (j = 0; j < SPIDER_NUM_JOINTS; j++) {
        if (q[j] < cfg->joint_min_rad[j] - 1e-5f
            || q[j] > cfg->joint_max_rad[j] + 1e-5f) {
            return SPIDER_IK_JOINT_LIMIT;
        }
    }
    out_q_rad[0] = q[0];
    out_q_rad[1] = q[1];
    out_q_rad[2] = q[2];
    return SPIDER_IK_OK;
}

spider_ik_status_t spider_pose_solve_6legs(
    const float feet_world[SPIDER_NUM_LEGS][3],
    const float normals_world[SPIDER_NUM_LEGS][3],
    const float suspensions_m[SPIDER_NUM_LEGS],
    const float body_pos[3],
    const float body_rpy_rad[3],
    const spider_kinematics_cfg_t *cfg,
    float out_q_rad[SPIDER_NUM_LEGS][SPIDER_NUM_JOINTS],
    float out_ankle_rad[SPIDER_NUM_LEGS]) {
    static const float up[3] = {0.0f, 0.0f, 1.0f};
    unsigned leg;
    if (!feet_world || !body_pos || !body_rpy_rad || !cfg
        || !out_q_rad || !out_ankle_rad) {
        return SPIDER_IK_BAD_INPUT;
    }
    for (leg = 0; leg < SPIDER_NUM_LEGS; leg++) {
        const float *normal = normals_world ? normals_world[leg] : up;
        float susp = suspensions_m ? suspensions_m[leg] : 0.0f;
        float ankle_world[3];
        float body_pt[3];
        float leg_pt[3];
        float n_body[3];
        float q[3];
        float base_yaw = 0.0f;
        float radial;
        float qa;
        spider_ik_status_t st;
        ankle_world[0] = feet_world[leg][0] + cfg->foot_pad_z_m * normal[0];
        ankle_world[1] = feet_world[leg][1] + cfg->foot_pad_z_m * normal[1];
        ankle_world[2] = feet_world[leg][2] + cfg->foot_pad_z_m * normal[2];
        spider_to_body(ankle_world, body_pos, body_rpy_rad, body_pt);
        if (!spider_body_to_leg(body_pt, leg, cfg, leg_pt)) {
            return SPIDER_IK_BAD_INPUT;
        }
        st = spider_leg_inverse(leg_pt, cfg, susp, q);
        if (st != SPIDER_IK_OK) {
            return st;
        }
        spider_leg_mount(leg, cfg, NULL, NULL, &base_yaw);
        spider_unrotate_rpy(normal, body_rpy_rad, n_body);
        radial = n_body[0] * cosf(base_yaw + q[0]) + n_body[1] * sinf(base_yaw + q[0]);
        qa = atan2f(radial, n_body[2]) - q[1] - q[2];
        if (qa < cfg->ankle_min_rad || qa > cfg->ankle_max_rad) {
            return SPIDER_IK_ANKLE_LIMIT;
        }
        out_q_rad[leg][0] = q[0];
        out_q_rad[leg][1] = q[1];
        out_q_rad[leg][2] = q[2];
        out_ankle_rad[leg] = qa;
    }
    return SPIDER_IK_OK;
}

void spider_fold_targets(const spider_kinematics_cfg_t *cfg,
                         float out_q_rad[SPIDER_NUM_LEGS][SPIDER_NUM_JOINTS]) {
    unsigned leg;
    if (!cfg || !out_q_rad) {
        return;
    }
    for (leg = 0; leg < SPIDER_NUM_LEGS; leg++) {
        float yaw = 0.0f;
        float sweep = cfg->fold_hip_yaw_sweep_rad;
        if (leg == SPIDER_LEG_FL) {
            yaw = -sweep;
        } else if (leg == SPIDER_LEG_FR) {
            yaw = sweep;
        } else if (leg == SPIDER_LEG_RL) {
            yaw = sweep;
        } else if (leg == SPIDER_LEG_RR) {
            yaw = -sweep;
        }
        out_q_rad[leg][0] = yaw;
        out_q_rad[leg][1] = cfg->fold_hip_pitch_rad;
        out_q_rad[leg][2] = cfg->fold_knee_pitch_rad;
    }
}

void spider_wheel_differential(float vx_m_s, float wz_rad_s,
                               const spider_kinematics_cfg_t *cfg,
                               float *out_left_rad_s, float *out_right_rad_s) {
    float radius;
    float half_track;
    float limit;
    float left;
    float right;
    if (!cfg || cfg->wheel_radius_m <= 1e-6f) {
        if (out_left_rad_s) {
            *out_left_rad_s = 0.0f;
        }
        if (out_right_rad_s) {
            *out_right_rad_s = 0.0f;
        }
        return;
    }
    radius = cfg->wheel_radius_m;
    half_track = 0.5f * cfg->wheel_track_m;
    limit = cfg->wheel_max_rad_s;
    left = clampf((vx_m_s - wz_rad_s * half_track) / radius, -limit, limit);
    right = clampf((vx_m_s + wz_rad_s * half_track) / radius, -limit, limit);
    if (out_left_rad_s) {
        *out_left_rad_s = left;
    }
    if (out_right_rad_s) {
        *out_right_rad_s = right;
    }
}
