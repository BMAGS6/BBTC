/**
 * @file
 * @brief EB3.2 aerodynamic-angle kinematics.
 *
 * This implementation consumes only an EB3.1 body-frame
 * projectile-relative-air vector and derives angle of attack and sideslip.
 *
 * The implementation intentionally does not normalize the complete input
 * vector. Aerodynamic angles depend on direction, not magnitude, and a
 * full-vector normalization would introduce unnecessary arithmetic and could
 * destroy meaningful component ratios at extreme dynamic range.
 *
 * Sideslip deserves particular care. Its mathematical definition is:
 *
 *     beta = atan2(v, hypot(u, w))
 *
 * but `hypot(u, w)` can mathematically exceed a scalar family's largest finite
 * value even when both input components and the final angle are representable.
 * EB3.2 therefore evaluates beta from dimensionless common-scale ratios rather
 * than forming that potentially overflowing projection magnitude.
 */

#include <bbtc/external_ballistics/aerodynamic_angles.h>

#include <math.h>
#include <stddef.h>


/**
 * @brief Define one complete native-scalar EB3.2 evaluator.
 *
 * Each expansion remains entirely within its scalar family. In particular,
 * float never routes through double, and long double is never reduced to
 * double merely to reuse a mathematical operation.
 *
 * The algorithm is intentionally transactional:
 *
 * 1. validate the output pointer;
 * 2. copy the complete input before touching caller output;
 * 3. clear caller output;
 * 4. apply deterministic NaN-before-infinity diagnostics;
 * 5. reject physical angle degeneracies;
 * 6. evaluate alpha and beta into local storage;
 * 7. verify generated finiteness; and
 * 8. commit the complete result exactly once.
 */
#define BBTC_EB_DEFINE_AERODYNAMIC_ANGLES_EVALUATOR(                     \
    SUFFIX, SCALAR, VEC_T, RESULT_T, ATAN2_FN, HYPOT_FN, FABS_FN,       \
    FMAX_FN                                                               \
)                                                                         \
    bbtc_status_e                                                         \
    bbtc_eb_aerodynamic_angles_evaluate_##SUFFIX(                         \
        const VEC_T* const                                                \
            projectile_relative_to_air_velocity_body_m_per_s,             \
        RESULT_T* const out_aerodynamic_angles                            \
    )                                                                     \
    {                                                                     \
        if (out_aerodynamic_angles == NULL)                               \
            return BBTC_STATUS_INVALID_ARGUMENT;                          \
                                                                          \
        if (projectile_relative_to_air_velocity_body_m_per_s == NULL)     \
        {                                                                 \
            *out_aerodynamic_angles = (RESULT_T){0};                      \
            return BBTC_STATUS_INVALID_ARGUMENT;                          \
        }                                                                 \
                                                                          \
        /*                                                                \
         * Preserve the complete caller input before clearing output.     \
         * The public types are distinct and aliasing is outside the       \
         * contract, but local preservation keeps validation and failure   \
         * behavior simple, deterministic, and future-proof.              \
         */                                                               \
        VEC_T relative_air_body =                                         \
            *projectile_relative_to_air_velocity_body_m_per_s;            \
                                                                          \
        *out_aerodynamic_angles = (RESULT_T){0};                          \
                                                                          \
        const SCALAR input_values[] =                                     \
        {                                                                 \
            relative_air_body.x,                                          \
            relative_air_body.y,                                          \
            relative_air_body.z                                           \
        };                                                                \
                                                                          \
        /* NaN has global precedence over infinity across the input. */   \
        for (size_t i = 0;                                                \
             i < sizeof(input_values) / sizeof(input_values[0]);          \
             ++i)                                                         \
        {                                                                 \
            if (isnan(input_values[i]))                                   \
                return BBTC_STATUS_NAN_INPUT;                             \
        }                                                                 \
                                                                          \
        for (size_t i = 0;                                                \
             i < sizeof(input_values) / sizeof(input_values[0]);          \
             ++i)                                                         \
        {                                                                 \
            if (isinf(input_values[i]))                                   \
                return BBTC_STATUS_NONFINITE_INPUT;                       \
        }                                                                 \
                                                                          \
        /*                                                                \
         * Signed zero is not a physical direction distinction.           \
         * Reassigning exact zeros canonicalizes -0 to +0 before atan2     \
         * can use the sign bit to choose a branch endpoint.              \
         */                                                               \
        if (relative_air_body.x == (SCALAR)0)                             \
            relative_air_body.x = (SCALAR)0;                             \
                                                                          \
        if (relative_air_body.y == (SCALAR)0)                             \
            relative_air_body.y = (SCALAR)0;                             \
                                                                          \
        if (relative_air_body.z == (SCALAR)0)                             \
            relative_air_body.z = (SCALAR)0;                             \
                                                                          \
        const SCALAR u = relative_air_body.x;                             \
        const SCALAR v = relative_air_body.y;                             \
        const SCALAR w = relative_air_body.z;                             \
                                                                          \
        /*                                                                \
         * Exact zero has no relative-air direction at all. It is listed  \
         * separately from pure lateral motion to preserve the contract's  \
         * explicit diagnostic sequence even though both map to the same   \
         * public status.                                                  \
         */                                                               \
        if (u == (SCALAR)0 && v == (SCALAR)0 && w == (SCALAR)0)          \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                            \
                                                                          \
        const SCALAR abs_u = FABS_FN(u);                                  \
        const SCALAR abs_v = FABS_FN(v);                                  \
        const SCALAR abs_w = FABS_FN(w);                                  \
        const SCALAR maximum_xz = FMAX_FN(abs_u, abs_w);                  \
                                                                          \
        /*                                                                \
         * A nonzero vector lying exactly on +/-Y has beta = +/-pi/2,     \
         * but alpha is undefined because its X-Z projection is zero.     \
         */                                                               \
        if (maximum_xz == (SCALAR)0)                                      \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                            \
                                                                          \
        /*                                                                \
         * Scale only the X-Z projection. Since maximum_xz is one of the  \
         * finite nonzero component magnitudes, both divisions are safe   \
         * and at least one scaled component has magnitude exactly one.   \
         * Therefore h_xz is bounded to [1, sqrt(2)] without requiring    \
         * the unscaled hypot(u, w) to be representable.                  \
         */                                                               \
        const SCALAR scaled_u = u / maximum_xz;                           \
        const SCALAR scaled_w = w / maximum_xz;                           \
        const SCALAR h_xz = HYPOT_FN(scaled_u, scaled_w);                 \
                                                                          \
        if (!isfinite(h_xz) || h_xz <= (SCALAR)0)                         \
            return BBTC_STATUS_NUMERICAL_FAILURE;                         \
                                                                          \
        SCALAR alpha = (SCALAR)0;                                         \
                                                                          \
        /*                                                                \
         * For the exact negative-X projection, force the positive pi     \
         * branch endpoint after signed-zero canonicalization. For every  \
         * non-axis-aligned direction, preserve native atan2 branch-cut    \
         * behavior exactly as frozen by the contract.                    \
         */                                                               \
        if (u < (SCALAR)0 && w == (SCALAR)0)                              \
            alpha = FABS_FN(ATAN2_FN(w, u));                              \
        else                                                              \
            alpha = ATAN2_FN(w, u);                                       \
                                                                          \
        SCALAR beta = (SCALAR)0;                                          \
                                                                          \
        if (abs_v <= maximum_xz)                                          \
        {                                                                 \
            /*                                                            \
             * Scale v by the same X-Z reference. No unscaled X-Z norm is \
             * formed, so even u = w = MAX remains a valid angle input.   \
             */                                                           \
            beta = ATAN2_FN(v / maximum_xz, h_xz);                        \
        }                                                                 \
        else                                                              \
        {                                                                 \
            /*                                                            \
             * When |v| dominates, invert the common scale so no ratio    \
             * can overflow. maximum_xz / |v| is in [0, 1). It may       \
             * legitimately underflow to zero for an extremely lateral    \
             * but still nondegenerate direction; atan2 then returns the  \
             * representable +/-pi/2 endpoint without reclassifying the    \
             * original physical input as pure lateral.                   \
             */                                                           \
            const SCALAR lateral_sign =                                   \
                v > (SCALAR)0 ? (SCALAR)1 : (SCALAR)-1;                  \
            const SCALAR projection_over_lateral =                        \
                (maximum_xz / abs_v) * h_xz;                              \
                                                                          \
            beta = ATAN2_FN(lateral_sign, projection_over_lateral);       \
        }                                                                 \
                                                                          \
        if (!isfinite(alpha) || !isfinite(beta))                          \
            return BBTC_STATUS_NUMERICAL_FAILURE;                         \
                                                                          \
        /* Output signed zero is canonicalized just like input zero. */   \
        if (alpha == (SCALAR)0)                                           \
            alpha = (SCALAR)0;                                           \
                                                                          \
        if (beta == (SCALAR)0)                                            \
            beta = (SCALAR)0;                                            \
                                                                          \
        const RESULT_T result =                                           \
        {                                                                 \
            .angle_of_attack_rad = alpha,                                 \
            .sideslip_angle_rad = beta                                    \
        };                                                                \
                                                                          \
        *out_aerodynamic_angles = result;                                 \
        return BBTC_STATUS_SUCCESS;                                       \
    }

BBTC_EB_DEFINE_AERODYNAMIC_ANGLES_EVALUATOR(
    float,
    float,
    bbtc_eb_vec3_float_t,
    bbtc_eb_aerodynamic_angles_float_t,
    atan2f,
    hypotf,
    fabsf,
    fmaxf
)

BBTC_EB_DEFINE_AERODYNAMIC_ANGLES_EVALUATOR(
    double,
    double,
    bbtc_eb_vec3_double_t,
    bbtc_eb_aerodynamic_angles_double_t,
    atan2,
    hypot,
    fabs,
    fmax
)

BBTC_EB_DEFINE_AERODYNAMIC_ANGLES_EVALUATOR(
    long_double,
    long double,
    bbtc_eb_vec3_long_double_t,
    bbtc_eb_aerodynamic_angles_long_double_t,
    atan2l,
    hypotl,
    fabsl,
    fmaxl
)

#undef BBTC_EB_DEFINE_AERODYNAMIC_ANGLES_EVALUATOR
