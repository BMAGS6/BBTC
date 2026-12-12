/**
 * @file baseline_rotational_damping_model.c
 * @brief EB4.3 baseline body-axis rotational-damping coefficient evaluation.
 *
 * This implementation intentionally keeps EB4.3 narrow and transparent.
 *
 * The physical law is only:
 *
 *     Delta C_l = C_l_p * p_hat
 *     Delta C_m = C_m_q * q_hat
 *     Delta C_n = C_n_r * r_hat
 *
 * with all force-coefficient contributions equal to zero.
 *
 * `p_hat`, `q_hat`, and `r_hat` are not reconstructed here. EB4.1 remains the
 * single source of truth for the d/(2V) normalization, while EB4.2 remains the
 * generic request/dispatch boundary. EB4.4 will own static-plus-damping
 * composition.
 *
 * The damping derivatives are interpreted as BODY-axis, center-of-mass
 * referenced slopes. This follows the accepted EB4.3 contract and the
 * conventional missile damping form documented by NASA/CR-2012-217475.
 *
 * A notable numerical detail is total-incidence reconstruction. EB3.3 already
 * established exact endpoint semantics for alpha = +/-pi and
 * beta = +/-pi/2. Reusing those semantics prevents tiny ordinary-libm residues
 * such as sin(pi) != 0 from changing an inclusive calibration classification.
 */
#include <math.h>
#include <stddef.h>

#include <bbtc/external_ballistics/baseline_rotational_damping_model.h>


/**
 * @brief Define one native scalar family of the complete EB4.3 model.
 *
 * The control flow is shared because the accepted semantics are identical for
 * float, double, and long double. Every expansion nevertheless performs all
 * scalar arithmetic and transcendental evaluation in its own native family.
 *
 * The provider callback deliberately delegates to the direct evaluator. That
 * design matters: keeping the physical law, diagnostic precedence, endpoint
 * treatment, zero canonicalization, and applicability logic in one evaluator
 * prevents direct and provider-backed use from drifting into subtly different
 * models over time.
 */
#define BBTC_EB_DEFINE_BASELINE_ROTATIONAL_DAMPING_MODEL(                       \
    SUFFIX, SCALAR, ANGLES_T, RATES_T, MODEL_T, RESULT_T, PROVIDER_T,           \
    SIN_FN, COS_FN, HYPOT_FN, ATAN2_FN, FABS_FN                                 \
)                                                                               \
    bbtc_status_e                                                               \
    bbtc_eb_baseline_rotational_damping_model_validate_##SUFFIX(                \
        const MODEL_T* const model                                              \
    )                                                                           \
    {                                                                           \
        if (model == NULL)                                                      \
            return BBTC_STATUS_INVALID_ARGUMENT;                                \
                                                                                \
        const MODEL_T local_model = *model;                                     \
        const SCALAR values[] =                                                 \
        {                                                                       \
            local_model.roll_damping_derivative,                                \
            local_model.pitch_damping_derivative,                               \
            local_model.yaw_damping_derivative,                                 \
            local_model.minimum_calibrated_mach,                                \
            local_model.maximum_calibrated_mach,                                \
            local_model.maximum_calibrated_incidence_rad,                       \
            local_model.maximum_calibrated_absolute_spin_rate_parameter,        \
            local_model.maximum_calibrated_absolute_pitch_rate_parameter,       \
            local_model.maximum_calibrated_absolute_yaw_rate_parameter          \
        };                                                                      \
                                                                                \
        /*                                                                      \
         * NaN has global precedence over infinity across the complete model.   \
         * Two passes are intentional: field order must not affect diagnosis.   \
         */                                                                     \
        for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i)         \
        {                                                                       \
            if (isnan(values[i]))                                               \
                return BBTC_STATUS_NAN_INPUT;                                   \
        }                                                                       \
                                                                                \
        for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i)         \
        {                                                                       \
            if (isinf(values[i]))                                               \
                return BBTC_STATUS_NONFINITE_INPUT;                             \
        }                                                                       \
                                                                                \
        const SCALAR pi = FABS_FN(ATAN2_FN((SCALAR)0, (SCALAR)-1));             \
                                                                                \
        if (local_model.minimum_calibrated_mach < (SCALAR)0                     \
            || local_model.maximum_calibrated_mach < (SCALAR)0                  \
            || local_model.maximum_calibrated_incidence_rad < (SCALAR)0         \
            || local_model.maximum_calibrated_incidence_rad > pi                \
            || local_model.maximum_calibrated_absolute_spin_rate_parameter  < (SCALAR)0  \
            || local_model.maximum_calibrated_absolute_pitch_rate_parameter < (SCALAR)0  \
            || local_model.maximum_calibrated_absolute_yaw_rate_parameter   < (SCALAR)0) \
        {                                                                       \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                                  \
        }                                                                       \
                                                                                \
        if (local_model.maximum_calibrated_mach < local_model.minimum_calibrated_mach)   \
        {                                                                       \
            return BBTC_STATUS_INCONSISTENT_CONFIGURATION;                      \
        }                                                                       \
                                                                                \
        return BBTC_STATUS_SUCCESS;                                             \
    }                                                                           \
                                                                                \
                                                                                \
    bbtc_status_e                                                               \
    bbtc_eb_baseline_rotational_damping_model_evaluate_##SUFFIX(                \
        const SCALAR mach_number,                                               \
        const ANGLES_T* const aerodynamic_angles,                               \
        const RATES_T*  const dimensionless_body_rates,                         \
        const MODEL_T*  const model,                                            \
        RESULT_T*       const out_result                                        \
    )                                                                           \
    {                                                                           \
        if (out_result == NULL)                                                 \
            return BBTC_STATUS_INVALID_ARGUMENT;                                \
                                                                                \
        if (aerodynamic_angles == NULL                                          \
            || dimensionless_body_rates == NULL                                 \
            || model == NULL)                                                   \
        {                                                                       \
            *out_result = (RESULT_T){0};                                        \
            return BBTC_STATUS_INVALID_ARGUMENT;                                \
        }                                                                       \
                                                                                \
        /*                                                                      \
         * Copy every borrowed record before clearing output. The public        \
         * contract does not support overlapping records, but local copies      \
         * also make input immutability explicit and keep ordinary calls        \
         * transactional even as later implementation details evolve.           \
         */                                                                     \
        ANGLES_T local_angles = *aerodynamic_angles;                            \
        const RATES_T local_rates = *dimensionless_body_rates;                  \
        const MODEL_T local_model = *model;                                     \
                                                                                \
        *out_result = (RESULT_T){0};                                            \
                                                                                \
        const SCALAR values[] =                                                 \
        {                                                                       \
            mach_number,                                                        \
            local_angles.angle_of_attack_rad,                                   \
            local_angles.sideslip_angle_rad,                                    \
            local_rates.spin_rate_parameter,                                    \
            local_rates.pitch_rate_parameter,                                   \
            local_rates.yaw_rate_parameter,                                     \
            local_model.roll_damping_derivative,                                \
            local_model.pitch_damping_derivative,                               \
            local_model.yaw_damping_derivative,                                 \
            local_model.minimum_calibrated_mach,                                \
            local_model.maximum_calibrated_mach,                                \
            local_model.maximum_calibrated_incidence_rad,                       \
            local_model.maximum_calibrated_absolute_spin_rate_parameter,        \
            local_model.maximum_calibrated_absolute_pitch_rate_parameter,       \
            local_model.maximum_calibrated_absolute_yaw_rate_parameter          \
        };                                                                      \
                                                                                \
        /* Global NaN precedence covers request and model together. */          \
        for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i)         \
        {                                                                       \
            if (isnan(values[i]))                                               \
                return BBTC_STATUS_NAN_INPUT;                                   \
        }                                                                       \
                                                                                \
        for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i)         \
        {                                                                       \
            if (isinf(values[i]))                                               \
                return BBTC_STATUS_NONFINITE_INPUT;                             \
        }                                                                       \
                                                                                \
        const SCALAR pi      = FABS_FN(ATAN2_FN((SCALAR)0, (SCALAR)-1));        \
        const SCALAR half_pi = ATAN2_FN((SCALAR)1, (SCALAR)0);                  \
                                                                                \
        if (mach_number < (SCALAR)0                                             \
            || local_angles.angle_of_attack_rad < -pi                           \
            || local_angles.angle_of_attack_rad > pi                            \
            || local_angles.sideslip_angle_rad < -half_pi                       \
            || local_angles.sideslip_angle_rad > half_pi)                       \
        {                                                                       \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                                  \
        }                                                                       \
                                                                                \
        /*                                                                      \
         * Request-domain failures precede model configuration coherence,       \
         * matching the established BBTC aerodynamic-model diagnostic order.    \
         */                                                                     \
        if (local_model.minimum_calibrated_mach < (SCALAR)0                     \
            || local_model.maximum_calibrated_mach < (SCALAR)0                  \
            || local_model.maximum_calibrated_incidence_rad < (SCALAR)0         \
            || local_model.maximum_calibrated_incidence_rad > pi                \
            || local_model.maximum_calibrated_absolute_spin_rate_parameter  < (SCALAR)0  \
            || local_model.maximum_calibrated_absolute_pitch_rate_parameter < (SCALAR)0  \
            || local_model.maximum_calibrated_absolute_yaw_rate_parameter   < (SCALAR)0) \
        {                                                                       \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                                  \
        }                                                                       \
                                                                                \
        if (local_model.maximum_calibrated_mach < local_model.minimum_calibrated_mach) \
        {                                                                       \
            return BBTC_STATUS_INCONSISTENT_CONFIGURATION;                      \
        }                                                                       \
                                                                                \
        /*                                                                      \
         * Signed zero carries no distinct incidence meaning. Canonicalizing    \
         * only the local copies keeps caller storage untouched.                \
         */                                                                     \
        if (local_angles.angle_of_attack_rad == (SCALAR)0)                      \
            local_angles.angle_of_attack_rad = (SCALAR)0;                       \
                                                                                \
        if (local_angles.sideslip_angle_rad == (SCALAR)0)                       \
            local_angles.sideslip_angle_rad = (SCALAR)0;                        \
                                                                                \
        const SCALAR alpha = local_angles.angle_of_attack_rad;                  \
        const SCALAR beta  = local_angles.sideslip_angle_rad;                    \
                                                                                \
        SCALAR sin_alpha = (SCALAR)0;                                           \
        SCALAR cos_alpha = (SCALAR)0;                                           \
                                                                                \
        /*                                                                      \
         * Native sin(+/-pi) is generally a tiny residue. At the exact frozen   \
         * branch endpoint the represented flow direction is purely axial, so   \
         * manufacture the mathematically exact endpoint instead.               \
         */                                                                     \
        if (alpha == pi || alpha == -pi)                                        \
        {                                                                       \
            sin_alpha = (SCALAR)0;                                              \
            cos_alpha = (SCALAR)-1;                                             \
        }                                                                       \
        else                                                                    \
        {                                                                       \
            sin_alpha = SIN_FN(alpha);                                          \
            cos_alpha = COS_FN(alpha);                                          \
        }                                                                       \
                                                                                \
        SCALAR sin_beta = (SCALAR)0;                                            \
        SCALAR cos_beta = (SCALAR)0;                                            \
                                                                                \
        /*                                                                      \
         * The same exact-endpoint rule prevents cos(+/-pi/2) residue from     \
         * inventing an axial or body-Z component at pure lateral flow.         \
         */                                                                     \
        if (beta == half_pi)                                                    \
        {                                                                       \
            sin_beta = (SCALAR)1;                                               \
            cos_beta = (SCALAR)0;                                               \
        }                                                                       \
        else if (beta == -half_pi)                                              \
        {                                                                       \
            sin_beta = (SCALAR)-1;                                              \
            cos_beta = (SCALAR)0;                                               \
        }                                                                       \
        else                                                                    \
        {                                                                       \
            sin_beta = SIN_FN(beta);                                            \
            cos_beta = COS_FN(beta);                                            \
        }                                                                       \
                                                                                \
        if (!isfinite(sin_alpha) || !isfinite(cos_alpha)                       \
            || !isfinite(sin_beta) || !isfinite(cos_beta))                     \
        {                                                                       \
            return BBTC_STATUS_NUMERICAL_FAILURE;                               \
        }                                                                       \
                                                                                \
        const SCALAR direction_x  = cos_beta * cos_alpha;                        \
        const SCALAR transverse_y = sin_beta;                                   \
        const SCALAR transverse_z = cos_beta * sin_alpha;                       \
                                                                                \
        if (!isfinite(direction_x) || !isfinite(transverse_y)                  \
            || !isfinite(transverse_z))                                         \
        {                                                                       \
            return BBTC_STATUS_NUMERICAL_FAILURE;                               \
        }                                                                       \
                                                                                \
        const SCALAR transverse_magnitude =                                    \
            HYPOT_FN(transverse_y, transverse_z);                               \
        const SCALAR incidence =                                                \
            ATAN2_FN(transverse_magnitude, direction_x);                        \
                                                                                \
        if (!isfinite(transverse_magnitude) || !isfinite(incidence)            \
            || incidence < (SCALAR)0 || incidence > pi)                        \
        {                                                                       \
            return BBTC_STATUS_NUMERICAL_FAILURE;                               \
        }                                                                       \
                                                                                \
        /*                                                                      \
         * Each damping term is algebraically independent. Short-circuit an    \
         * exact zero before multiplication so zero * huge-finite remains      \
         * canonical +0 without needlessly exercising the multiplier.          \
         */                                                                     \
        SCALAR roll_moment  = (SCALAR)0;                                         \
        SCALAR pitch_moment = (SCALAR)0;                                        \
        SCALAR yaw_moment   = (SCALAR)0;                                          \
                                                                                \
        if (local_model.roll_damping_derivative != (SCALAR)0                   \
            && local_rates.spin_rate_parameter != (SCALAR)0)                   \
        {                                                                       \
            roll_moment =                                                       \
                local_model.roll_damping_derivative                            \
              * local_rates.spin_rate_parameter;                              \
        }                                                                       \
                                                                                \
        if (local_model.pitch_damping_derivative != (SCALAR)0                  \
            && local_rates.pitch_rate_parameter  != (SCALAR)0)                  \
        {                                                                       \
            pitch_moment =                                                      \
                local_model.pitch_damping_derivative                            \
              * local_rates.pitch_rate_parameter;                               \
        }                                                                       \
                                                                                \
        if (local_model.yaw_damping_derivative != (SCALAR)0                     \
            && local_rates.yaw_rate_parameter != (SCALAR)0)                     \
        {                                                                       \
            yaw_moment =                                                        \
                local_model.yaw_damping_derivative                              \
              * local_rates.yaw_rate_parameter;                                 \
        }                                                                       \
                                                                                \
        if (!isfinite(roll_moment) || !isfinite(pitch_moment)                   \
            || !isfinite(yaw_moment))                                           \
        {                                                                       \
            return BBTC_STATUS_NUMERICAL_FAILURE;                               \
        }                                                                       \
                                                                                \
        /* Every exact generated zero is public canonical positive zero. */     \
        if (roll_moment == (SCALAR)0)                                           \
            roll_moment = (SCALAR)0;                                            \
        if (pitch_moment == (SCALAR)0)                                          \
            pitch_moment = (SCALAR)0;                                           \
        if (yaw_moment == (SCALAR)0)                                            \
            yaw_moment = (SCALAR)0;                                             \
                                                                                \
        bbtc_applicability_flags_t applicability_flags =                        \
            BBTC_APPLICABILITY_NONE_REPORTED;                                   \
                                                                                \
        if (mach_number < local_model.minimum_calibrated_mach                  \
            || mach_number > local_model.maximum_calibrated_mach               \
            || incidence > local_model.maximum_calibrated_incidence_rad        \
            || FABS_FN(local_rates.spin_rate_parameter)                        \
                > local_model.maximum_calibrated_absolute_spin_rate_parameter       \
            || FABS_FN(local_rates.pitch_rate_parameter)                            \
                > local_model.maximum_calibrated_absolute_pitch_rate_parameter      \
            || FABS_FN(local_rates.yaw_rate_parameter)                              \
                > local_model.maximum_calibrated_absolute_yaw_rate_parameter)       \
        {                                                                           \
            applicability_flags |= BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN;   \
        }                                                                       \
                                                                                \
        const RESULT_T result =                                                 \
        {                                                                       \
            .coefficients =                                                     \
            {                                                                   \
                .force_x_coefficient      = (SCALAR)0,                          \
                .force_y_coefficient      = (SCALAR)0,                          \
                .force_z_coefficient      = (SCALAR)0,                          \
                .roll_moment_coefficient  = roll_moment,                        \
                .pitch_moment_coefficient = pitch_moment,                       \
                .yaw_moment_coefficient   = yaw_moment                          \
            },                                                                  \
            .applicability_flags = applicability_flags                          \
        };                                                                      \
                                                                                \
        *out_result = result;                                                   \
        return BBTC_STATUS_SUCCESS;                                             \
    }                                                                           \
                                                                                \
                                                                                \
    static bbtc_status_e                                                        \
    bbtc_eb_baseline_rotational_damping_model_provider_callback_##SUFFIX(       \
        const void* const context,                                              \
        const SCALAR mach_number,                                               \
        const ANGLES_T* const aerodynamic_angles,                               \
        const RATES_T* const dimensionless_body_rates,                          \
        RESULT_T* const out_result                                              \
    )                                                                           \
    {                                                                           \
        /*                                                                      \
         * Delegate instead of duplicating the damping law. The public direct \
         * evaluator remains the one source of model semantics.                \
         */                                                                     \
        return bbtc_eb_baseline_rotational_damping_model_evaluate_##SUFFIX(     \
            mach_number,                                                        \
            aerodynamic_angles,                                                 \
            dimensionless_body_rates,                                           \
            context,                                                            \
            out_result                                                          \
        );                                                                      \
    }                                                                           \
                                                                                \
                                                                                \
    bbtc_status_e                                                               \
    bbtc_eb_baseline_rotational_damping_model_provider_bind_##SUFFIX(           \
        const MODEL_T* const model,                                             \
        PROVIDER_T* const out_provider                                          \
    )                                                                           \
    {                                                                           \
        if (out_provider == NULL)                                               \
            return BBTC_STATUS_INVALID_ARGUMENT;                                \
                                                                                \
        /* Fail closed before inspecting any caller-supplied model state. */    \
        *out_provider = (PROVIDER_T){0};                                        \
                                                                                \
        if (model == NULL)                                                      \
            return BBTC_STATUS_INVALID_ARGUMENT;                                \
                                                                                \
        const bbtc_status_e status =                                            \
            bbtc_eb_baseline_rotational_damping_model_validate_##SUFFIX(        \
                model                                                           \
            );                                                                  \
                                                                                \
        if (status != BBTC_STATUS_SUCCESS)                                      \
            return status;                                                      \
                                                                                \
        const PROVIDER_T provider =                                             \
        {                                                                       \
            .evaluate =                                                         \
                bbtc_eb_baseline_rotational_damping_model_provider_callback_    \
                    ##SUFFIX,                                                   \
            .context = model                                                    \
        };                                                                      \
                                                                                \
        *out_provider = provider;                                               \
        return BBTC_STATUS_SUCCESS;                                             \
    }


BBTC_EB_DEFINE_BASELINE_ROTATIONAL_DAMPING_MODEL(
    float,
    float,
    bbtc_eb_aerodynamic_angles_float_t,
    bbtc_eb_dimensionless_body_rates_float_t,
    bbtc_eb_baseline_rotational_damping_model_float_t,
    bbtc_eb_aerodynamic_coefficient_result_float_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t,
    sinf,
    cosf,
    hypotf,
    atan2f,
    fabsf
)

BBTC_EB_DEFINE_BASELINE_ROTATIONAL_DAMPING_MODEL(
    double,
    double,
    bbtc_eb_aerodynamic_angles_double_t,
    bbtc_eb_dimensionless_body_rates_double_t,
    bbtc_eb_baseline_rotational_damping_model_double_t,
    bbtc_eb_aerodynamic_coefficient_result_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t,
    sin,
    cos,
    hypot,
    atan2,
    fabs
)

BBTC_EB_DEFINE_BASELINE_ROTATIONAL_DAMPING_MODEL(
    long_double,
    long double,
    bbtc_eb_aerodynamic_angles_long_double_t,
    bbtc_eb_dimensionless_body_rates_long_double_t,
    bbtc_eb_baseline_rotational_damping_model_long_double_t,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t,
    sinl,
    cosl,
    hypotl,
    atan2l,
    fabsl
)

#undef BBTC_EB_DEFINE_BASELINE_ROTATIONAL_DAMPING_MODEL
