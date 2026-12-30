// File: /home/kami/motion-guard/tests/formal/cbmc_motion_proof.c
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if defined(__CPROVER__) || defined(CB_FORMAL_CBMC)
// Bypass glibc 2.43 <math.h> C11 _Generic/__builtin_isfinite and provide exact IEEE-754 finiteness
#define _MATH_H 1
#define _BITS_MATHCALLS_H 1
#define INFINITY (__builtin_inff())
#define NAN (__builtin_nanf(""))
static inline bool cbmc_isfinite(double x) {
    return (x - x) == 0.0;
}
static inline double cbmc_absd(double x) {
    return (x < 0.0) ? -x : x;
}
static inline float cbmc_absf(float x) {
    return (x < 0.0f) ? -x : x;
}
#define isfinite(x) cbmc_isfinite((double)(x))
extern uint8_t nondet_uint8(void);
extern uint16_t nondet_uint16(void);
extern uint32_t nondet_uint32(void);
extern uint64_t nondet_uint64(void);
extern size_t nondet_size_t(void);
extern double nondet_double(void);
extern float nondet_float(void);
#else
#include <assert.h>
#include <math.h>
#define __CPROVER_assume(x) do { if (!(x)) return 0; } while (0)
#define __CPROVER_assert(x, msg) assert(x)
static inline double cbmc_absd(double x) { return fabs(x); }
static inline float cbmc_absf(float x) { return fabsf(x); }
static uint8_t nondet_uint8(void) { return 0; }
static uint16_t nondet_uint16(void) { return 0; }
static uint32_t nondet_uint32(void) { return 0; }
static uint64_t nondet_uint64(void) { return 0; }
static size_t nondet_size_t(void) { return 32; }
static double nondet_double(void) { return 0.0; }
static float nondet_float(void) { return 0.0f; }
#endif

typedef enum {
    MOT_PASS = 0,
    MOT_REJECT_MALFORMED = 1,
    MOT_REJECT_ECAT_SURGE = 2,
    MOT_REJECT_ECAT_WKC = 3,
    MOT_REJECT_CAN_ID = 4,
    MOT_REJECT_CAN_OVERRIDE = 5,
    MOT_REJECT_SHM_COLLISION = 6,
    MOT_REJECT_SHM_BRAKE = 7,
    MOT_REJECT_CBF = 8,
    MOT_REJECT_TSN_JITTER = 9,
    MOT_REJECT_SURGICAL_KOZ = 10
} mot_status_t;

typedef struct {
    uint32_t magic;
    uint32_t node_id;
    float velocity_mps;
    float accel_mps2;
    float min_obstacle_m;
    float brake_temp_c;
} shm_motion_frame_t;

typedef struct {
    uint32_t magic;
    uint32_t cycle_seq;
    uint64_t tx_ptp_ns;
    float tip_x_mm;
    float tip_y_mm;
    float tip_z_mm;
    float force_n;
    float artery_x_mm;
    float artery_y_mm;
    float artery_z_mm;
} surgical_tsn_frame_t;

typedef struct {
    double position_mm;
    double velocity_mps;
    double accel_mps2;
    double torque_nm;
} motion_state_t;

typedef struct {
    double max_position_mm;
    double max_velocity_mps;
    double max_torque_nm;
    double nagumo_alpha;
} motion_cbf_limits_t;

// Faithful C11 model of EthercatL2Validator::validate_pdu
static mot_status_t verify_ethercat_pdu(const uint8_t *buf, size_t len) {
    if (buf == NULL || len < 22U) {
        return MOT_REJECT_MALFORMED;
    }
    const uint16_t hdr = (uint16_t)(((uint32_t)buf[0]) | ((uint32_t)buf[1] << 8U));
    const uint16_t type = (uint16_t)((hdr >> 12U) & 0x0FU);
    const uint16_t pdu_len = (uint16_t)(hdr & 0x07FFU);

    if (type != 1U || pdu_len < 20U || ((size_t)pdu_len + 2U) > len) {
        return MOT_REJECT_MALFORMED;
    }

    float accel = 0.0f;
    float radius = 0.0f;
    memcpy(&accel, &buf[12], 4U);
    memcpy(&radius, &buf[16], 4U);

    if (!isfinite(accel) || !isfinite(radius)) {
        return MOT_REJECT_MALFORMED;
    }
    if (cbmc_absf(accel) > 15.0f || cbmc_absf(radius) > 850.0f) {
        return MOT_REJECT_ECAT_SURGE;
    }

    const uint16_t wkc = (uint16_t)(((uint32_t)buf[20]) | ((uint32_t)buf[21] << 8U));
    if (wkc < 1U) {
        return MOT_REJECT_ECAT_WKC;
    }
    return MOT_PASS;
}

// Faithful C11 model of CanFdBusValidator::validate_frame (w/ Option A policy finiteness)
static mot_status_t verify_canfd_frame(const uint8_t *buf, size_t len, float max_steer, float max_torque) {
    if (buf == NULL || len < 16U) {
        return MOT_REJECT_MALFORMED;
    }
    uint32_t raw_id = 0U;
    memcpy(&raw_id, &buf[0], 4U);
    const uint32_t can_id = raw_id & 0x1FFFFFFFU;
    const uint8_t dlc = buf[4];

    if (can_id < 0x100U || can_id > 0x5FFU) {
        return MOT_REJECT_CAN_ID;
    }

    if (dlc >= 8U && len >= 16U) {
        float steer = 0.0f;
        float torque = 0.0f;
        memcpy(&steer, &buf[8], 4U);
        memcpy(&torque, &buf[12], 4U);
        if (!isfinite(steer) || !isfinite(torque) || !isfinite(max_steer) || !isfinite(max_torque)) {
            return MOT_REJECT_MALFORMED;
        }
        if (cbmc_absf(steer) > max_steer || cbmc_absf(torque) > max_torque) {
            return MOT_REJECT_CAN_OVERRIDE;
        }
    }
    return MOT_PASS;
}

// Faithful C11 model of ShmMotionValidator::validate_slot
static mot_status_t verify_shm_motion(const uint8_t *buf, size_t len) {
    if (buf == NULL || len < sizeof(shm_motion_frame_t)) {
        return MOT_REJECT_MALFORMED;
    }
    shm_motion_frame_t f;
    memcpy(&f, buf, sizeof(f));
    if (f.magic != 0x4D4F5431U ||
        !isfinite(f.velocity_mps) || !isfinite(f.accel_mps2) ||
        !isfinite(f.min_obstacle_m) || !isfinite(f.brake_temp_c)) {
        return MOT_REJECT_MALFORMED;
    }
    if (f.brake_temp_c > 320.0f) {
        return MOT_REJECT_SHM_BRAKE;
    }
    if (cbmc_absf(f.velocity_mps) > 0.2f && f.min_obstacle_m < 0.50f) {
        return MOT_REJECT_SHM_COLLISION;
    }
    if (cbmc_absf(f.velocity_mps) > 12.0f) {
        return MOT_REJECT_CBF;
    }
    return MOT_PASS;
}

// Faithful C11 model of SurgicalTsnValidator::validate_frame (squared-KOZ equivalence avoids libm sqrt)
static mot_status_t verify_surgical_tsn(
    const uint8_t *buf,
    size_t len,
    uint64_t rx_ptp_ns,
    uint64_t *last_rx_ns,
    bool *initialized)
{
    if (buf == NULL || len < sizeof(surgical_tsn_frame_t)) {
        return MOT_REJECT_MALFORMED;
    }
    surgical_tsn_frame_t f;
    memcpy(&f, buf, sizeof(f));
    if (f.magic != 0x53555247U ||
        !isfinite(f.tip_x_mm) || !isfinite(f.tip_y_mm) || !isfinite(f.tip_z_mm) ||
        !isfinite(f.artery_x_mm) || !isfinite(f.artery_y_mm) || !isfinite(f.artery_z_mm) ||
        !isfinite(f.force_n)) {
        return MOT_REJECT_MALFORMED;
    }

    const uint64_t nom_ns = 1000000ULL;
    const uint64_t max_jit_ns = 500000ULL;
    if (*initialized && rx_ptp_ns > 0ULL && *last_rx_ns > 0ULL) {
        if (rx_ptp_ns < *last_rx_ns) {
            return MOT_REJECT_TSN_JITTER;
        }
        const uint64_t dt = rx_ptp_ns - *last_rx_ns;
        const uint64_t jitter = (dt >= nom_ns) ? (dt - nom_ns) : (nom_ns - dt);
        if (jitter > max_jit_ns) {
            return MOT_REJECT_TSN_JITTER;
        }
    }
    *last_rx_ns = rx_ptp_ns;
    *initialized = true;

    const double dx = (double)f.tip_x_mm - (double)f.artery_x_mm;
    const double dy = (double)f.tip_y_mm - (double)f.artery_y_mm;
    const double dz = (double)f.tip_z_mm - (double)f.artery_z_mm;
    const double dist_sq = (dx * dx) + (dy * dy) + (dz * dz);
    if (dist_sq < (3.0 * 3.0) || cbmc_absf(f.force_n) > 8.0f) {
        return MOT_REJECT_SURGICAL_KOZ;
    }
    return MOT_PASS;
}

// Faithful C11 model of Option A MotionCbfGate::evaluate & clamp_safe_acceleration
static mot_status_t verify_motion_cbf_eval(const motion_state_t *s, const motion_cbf_limits_t *l) {
    if (s == NULL || l == NULL ||
        !isfinite(l->max_position_mm) || l->max_position_mm <= 0.0 ||
        !isfinite(l->max_velocity_mps) || l->max_velocity_mps <= 0.0 ||
        !isfinite(l->max_torque_nm) || l->max_torque_nm <= 0.0 ||
        !isfinite(l->nagumo_alpha) || l->nagumo_alpha < 0.0 ||
        !isfinite(s->position_mm) || !isfinite(s->velocity_mps) ||
        !isfinite(s->accel_mps2) || !isfinite(s->torque_nm)) {
        return MOT_REJECT_MALFORMED;
    }
    if (cbmc_absd(s->position_mm) > l->max_position_mm || cbmc_absd(s->torque_nm) > l->max_torque_nm) {
        return MOT_REJECT_CBF;
    }
    const double h_v = l->max_velocity_mps - cbmc_absd(s->velocity_mps);
    if (h_v < 0.0) {
        return MOT_REJECT_CBF;
    }
    const double h_v_dot = (s->velocity_mps > 0.0)
                               ? -s->accel_mps2
                               : ((s->velocity_mps < 0.0) ? s->accel_mps2 : -cbmc_absd(s->accel_mps2));
    if ((h_v_dot + l->nagumo_alpha * h_v) < 0.0) {
        return MOT_REJECT_CBF;
    }
    return MOT_PASS;
}

static double verify_clamp_safe_accel(const motion_state_t *s, const motion_cbf_limits_t *l) {
    const double h_v = l->max_velocity_mps - cbmc_absd(s->velocity_mps);
    const double max_out = l->nagumo_alpha * h_v;
    if (s->velocity_mps > 0.0) {
        return (s->accel_mps2 < max_out) ? s->accel_mps2 : max_out;
    }
    if (s->velocity_mps < 0.0) {
        return (s->accel_mps2 > -max_out) ? s->accel_mps2 : -max_out;
    }
    const double sym = (max_out > 0.0) ? max_out : 0.0;
    if (s->accel_mps2 < -sym) return -sym;
    if (s->accel_mps2 > sym) return sym;
    return s->accel_mps2;
}

int main(void) {
    size_t len = nondet_size_t();
    __CPROVER_assume(len <= 64U);

    uint8_t buf[64];
    for (size_t i = 0; i < 64U; ++i) {
        buf[i] = nondet_uint8();
    }

    // 1. EtherCAT L2 PDU bounds & WKC
    mot_status_t est = verify_ethercat_pdu(buf, len);
    if (len < 22U) {
        __CPROVER_assert(est == MOT_REJECT_MALFORMED, "Short EtherCAT frame must reject");
    }

    // 2. CAN-FD ID bounds & Option A NaN-policy check
    mot_status_t cst_nan = verify_canfd_frame(buf, len, NAN, 250.0f);
    if (len >= 16U && buf[4] >= 8U) {
        __CPROVER_assert(cst_nan != MOT_PASS || (((buf[0] | ((uint32_t)buf[1] << 8U)) & 0xFFFFU) == 0U),
                         "NaN policy cannot pass 8-byte CAN-FD frame");
    }
    mot_status_t cst = verify_canfd_frame(buf, len, 35.0f, 250.0f);
    if (len < 16U) {
        __CPROVER_assert(cst == MOT_REJECT_MALFORMED, "Short CAN-FD frame must reject");
    }

    // 3. ShmMotion bounds & NaN rejection
    mot_status_t sst = verify_shm_motion(buf, len);
    if (len < sizeof(shm_motion_frame_t)) {
        __CPROVER_assert(sst == MOT_REJECT_MALFORMED, "Short ShmMotion slot must reject");
    }
    shm_motion_frame_t nan_shm = {0x4D4F5431U, 1U, 1.0f, NAN, 2.0f, 80.0f};
    __CPROVER_assert(verify_shm_motion((const uint8_t *)&nan_shm, sizeof(nan_shm)) == MOT_REJECT_MALFORMED,
                     "NaN accel in ShmMotion must reject malformed");

    // 4. Surgical TSN PTP jitter + KOZ check (two consecutive symbolic timestamps)
    uint64_t last_rx = 0ULL;
    bool tsn_init = false;
    uint64_t rx0 = nondet_uint64();
    uint64_t rx1 = nondet_uint64();
    (void)verify_surgical_tsn(buf, len, rx0, &last_rx, &tsn_init);
    if (tsn_init && rx0 > 0ULL && rx1 > 0ULL && rx1 < rx0 && len >= sizeof(surgical_tsn_frame_t)) {
        surgical_tsn_frame_t tf = {0x53555247U, 1U, 1000ULL, 10.0f, 10.0f, 5.0f, 2.0f, 0.0f, 0.0f, 0.0f};
        mot_status_t tst_back = verify_surgical_tsn((const uint8_t *)&tf, sizeof(tf), rx1, &last_rx, &tsn_init);
        __CPROVER_assert(tst_back == MOT_REJECT_TSN_JITTER, "Backward PTP timestamp must reject");
    }

    // 5. Option A Nagumo CBF v == 0.0 symmetric check & NaN limit rejection
    motion_cbf_limits_t lim = {850.0, 2.5, 120.0, 4.0};
    motion_state_t s_zero_neg = {0.0, 0.0, -50.0, 10.0};
    __CPROVER_assert(verify_motion_cbf_eval(&s_zero_neg, &lim) == MOT_REJECT_CBF,
                     "v == 0 with |a| > alpha*v_max must reject");
    s_zero_neg.accel_mps2 = verify_clamp_safe_accel(&s_zero_neg, &lim);
    __CPROVER_assert(verify_motion_cbf_eval(&s_zero_neg, &lim) == MOT_PASS,
                     "Clamped v == 0 acceleration must satisfy Nagumo invariance");

    motion_cbf_limits_t bad_lim = {850.0, NAN, 120.0, 4.0};
    motion_state_t s_ok = {100.0, 0.5, 0.0, 10.0};
    __CPROVER_assert(verify_motion_cbf_eval(&s_ok, &bad_lim) == MOT_REJECT_MALFORMED,
                     "NaN limit must reject malformed");

    return 0;
}