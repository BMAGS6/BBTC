/**
 * @file
 * @brief EB3.3 basic axisymmetric aerodynamic coefficient evaluation.
 *
 * EB3.3 is the first BBTC checkpoint that maps aerodynamic attitude into a
 * coefficient model. It remains deliberately dimensionless: no dynamic
 * pressure, reference area, reference diameter, force, or moment
 * dimensionalization occurs here.
 *
 * A particularly important design choice is that the evaluator does not treat
 * angle of attack and sideslip as globally Cartesian small-angle coordinates.
 * Instead, it reconstructs the represented unit projectile-relative-air
 * direction:
 *
 *     d_x = cos(beta) * cos(alpha)
 *     t_y = sin(beta)
 *     t_z = cos(beta) * sin(alpha)
 *
 * The two transverse components rotate naturally in the body Y-Z plane when an
 * axisymmetric projectile rolls about body +X.
 *
 * The axial model must also distinguish nose-first from base-first relative
 * flight. Using only sin(incidence)^2 would incorrectly impose fore-aft
 * symmetry. EB3.3 therefore uses:
 *
 *     h2 = sin(incidence / 2)^2
 *        = (1 - d_x) / 2
 *
 * but evaluates the forward-facing branch through an algebraically equivalent
 * expression that avoids subtracting nearly equal floating-point values.
 */

#include <bbtc/external_ballistics/basic_aerodynamic_model.h>

#include <math.h>
#include <stddef.h>


/**
 * @brief Define one complete native-scalar EB3.3 model family.
 *
 * Every expansion stays entirely within the selected scalar family. The macro
 * receives all transcendental operations explicitly so float cannot
 * accidentally route through double and long double cannot lose precision by
 * reuse of double helpers.
 *
 * Diagnostic ordering is intentionally implemented explicitly rather than by
 * immediately calling the public model validator from the evaluator. The
 * evaluator's accepted contract gives NaN global precedence across Mach,
 * angles, and every model scalar. That precedence can only be guaranteed after
 * all caller inputs have been copied and examined together.
 */
#define BBTC_EB_DEFINE_BASIC_AERODYNAMIC_MODEL(                                \
    SUFFIX, SCALAR, ANGLES_T, MODEL_T, RESULT_T,                               \
    SIN_FN, COS_FN, HYPOT_FN, ATAN2_FN, FABS_FN                                \
)                                                                              \
    bbtc_status_e                                                              \
    bbtc_eb_basic_aerodynamic_model_validate_##SUFFIX(                         \
        const MODEL_T* const model                                             \
    )                                                                          \
    {                                                                          \
        if (model == NULL)                                                     \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        const MODEL_T local_model = *model;                                    \
        const SCALAR values[] =                                                \
        {                                                                      \
            local_model.zero_incidence_axial_force_coefficient,                \
            local_model.backward_minus_forward_axial_force_coefficient,        \
            local_model.transverse_force_slope_per_rad,                        \
            local_model.transverse_moment_slope_per_rad,                       \
            local_model.minimum_calibrated_mach,                               \
            local_model.maximum_calibrated_mach,                               \
            local_model.maximum_calibrated_incidence_rad                       \
        };                                                                     \
                                                                               \
        /* NaN is classified before infinity across the complete model. */     \
        for (size_t i = 0;                                                     \
             i < sizeof(values) / sizeof(values[0]);                           \
             ++i)                                                              \
        {                                                                      \
            if (isnan(values[i]))                                              \
                return BBTC_STATUS_NAN_INPUT;                                  \
        }                                                                      \
                                                                               \
        for (size_t i = 0;                                                     \
             i < sizeof(values) / sizeof(values[0]);                           \
             ++i)                                                              \
        {                                                                      \
            if (isinf(values[i]))                                              \
                return BBTC_STATUS_NONFINITE_INPUT;                            \
        }                                                                      \
                                                                               \
        if (local_model.minimum_calibrated_mach < (SCALAR)0)                   \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                                 \
                                                                               \
        if (local_model.maximum_calibrated_mach < (SCALAR)0)                   \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                                 \
                                                                               \
        if (local_model.maximum_calibrated_incidence_rad < (SCALAR)0)          \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                                 \
                                                                               \
        /*                                                                     \
         * Construct pi from matching-family atan2 instead of relying on       \
         * non-standard M_PI or a constant from another scalar family.         \
         */                                                                    \
        const SCALAR pi = FABS_FN(ATAN2_FN((SCALAR)0, (SCALAR)-1));            \
                                                                               \
        if (local_model.maximum_calibrated_incidence_rad > pi)                 \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                                 \
                                                                               \
        if (local_model.maximum_calibrated_mach                                \
            < local_model.minimum_calibrated_mach)                             \
        {                                                                      \
            return BBTC_STATUS_INCONSISTENT_CONFIGURATION;                     \
        }                                                                      \
                                                                               \
        return BBTC_STATUS_SUCCESS;                                            \
    }                                                                          \
                                                                               \
                                                                               \
    bbtc_status_e                                                              \
    bbtc_eb_basic_aerodynamic_model_evaluate_##SUFFIX(                         \
        SCALAR mach_number,                                                    \
        const ANGLES_T* const aerodynamic_angles,                              \
        const MODEL_T* const model,                                            \
        RESULT_T* const out_result                                             \
    )                                                                          \
    {                                                                          \
        if (out_result == NULL)                                                \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        if (aerodynamic_angles == NULL || model == NULL)                       \
        {                                                                      \
            *out_result = (RESULT_T){0};                                       \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
        }                                                                      \
                                                                               \
        /*                                                                     \
         * Preserve every caller-owned input before touching output. This      \
         * keeps failure behavior transactional even if unusual caller         \
         * storage arrangements are presented to the implementation.           \
         */                                                                    \
        ANGLES_T local_angles = *aerodynamic_angles;                           \
        const MODEL_T local_model = *model;                                    \
                                                                               \
        *out_result = (RESULT_T){0};                                           \
                                                                               \
        const SCALAR input_values[] =                                          \
        {                                                                      \
            mach_number,                                                       \
            local_angles.angle_of_attack_rad,                                  \
            local_angles.sideslip_angle_rad,                                   \
            local_model.zero_incidence_axial_force_coefficient,                \
            local_model.backward_minus_forward_axial_force_coefficient,        \
            local_model.transverse_force_slope_per_rad,                        \
            local_model.transverse_moment_slope_per_rad,                       \
            local_model.minimum_calibrated_mach,                               \
            local_model.maximum_calibrated_mach,                               \
            local_model.maximum_calibrated_incidence_rad                       \
        };                                                                     \
                                                                               \
        /*                                                                     \
         * The accepted evaluator contract gives NaN global precedence.        \
         * Two separate passes are therefore deliberate: an infinity seen      \
         * early must not hide a NaN stored later in another input object.     \
         */                                                                    \
        for (size_t i = 0;                                                     \
             i < sizeof(input_values) / sizeof(input_values[0]);               \
             ++i)                                                              \
        {                                                                      \
            if (isnan(input_values[i]))                                        \
                return BBTC_STATUS_NAN_INPUT;                                  \
        }                                                                      \
                                                                               \
        for (size_t i = 0;                                                     \
             i < sizeof(input_values) / sizeof(input_values[0]);               \
             ++i)                                                              \
        {                                                                      \
            if (isinf(input_values[i]))                                        \
                return BBTC_STATUS_NONFINITE_INPUT;                            \
        }                                                                      \
                                                                               \
        if (mach_number < (SCALAR)0)                                           \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                                 \
                                                                               \
        const SCALAR pi = FABS_FN(ATAN2_FN((SCALAR)0, (SCALAR)-1));            \
        const SCALAR half_pi = ATAN2_FN((SCALAR)1, (SCALAR)0);                 \
                                                                               \
        if (local_angles.angle_of_attack_rad < -pi                             \
            || local_angles.angle_of_attack_rad > pi)                          \
        {                                                                      \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                                 \
        }                                                                      \
                                                                               \
        if (local_angles.sideslip_angle_rad < -half_pi                         \
            || local_angles.sideslip_angle_rad > half_pi)                      \
        {                                                                      \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                                 \
        }                                                                      \
                                                                               \
        /*                                                                     \
         * All numeric inputs are already known finite, so invoking the        \
         * public validator here cannot disturb global NaN/inf precedence.     \
         * It centralizes the remaining calibration-bound semantics.           \
         */                                                                    \
        const bbtc_status_e model_status =                                     \
            bbtc_eb_basic_aerodynamic_model_validate_##SUFFIX(                 \
                &local_model                                                   \
            );                                                                 \
                                                                               \
        if (model_status != BBTC_STATUS_SUCCESS)                               \
            return model_status;                                               \
                                                                               \
        /*                                                                     \
         * Signed zero has no distinct aerodynamic meaning. Canonicalizing     \
         * the represented angles prevents -0 from leaking into sin(),         \
         * products, and ultimately public coefficient signs.                  \
         */                                                                    \
        if (local_angles.angle_of_attack_rad == (SCALAR)0)                     \
            local_angles.angle_of_attack_rad = (SCALAR)0;                      \
                                                                               \
        if (local_angles.sideslip_angle_rad == (SCALAR)0)                      \
            local_angles.sideslip_angle_rad = (SCALAR)0;                       \
                                                                               \
        const SCALAR alpha = local_angles.angle_of_attack_rad;                 \
        const SCALAR beta = local_angles.sideslip_angle_rad;                   \
                                                                               \
        SCALAR sin_alpha = (SCALAR)0;                                          \
        SCALAR cos_alpha = (SCALAR)0;                                          \
                                                                               \
        /*                                                                     \
         * Native sin(pi) is normally a tiny nonzero approximation. At an      \
         * exact EB3.2 branch endpoint that would invent a transverse          \
         * component where the represented direction is physically axial.      \
         * The accepted contract therefore canonicalizes both +/-pi.           \
         */                                                                    \
        if (alpha == pi || alpha == -pi)                                       \
        {                                                                      \
            sin_alpha = (SCALAR)0;                                             \
            cos_alpha = (SCALAR)-1;                                            \
        }                                                                      \
        else                                                                   \
        {                                                                      \
            sin_alpha = SIN_FN(alpha);                                         \
            cos_alpha = COS_FN(alpha);                                         \
        }                                                                      \
                                                                               \
        SCALAR sin_beta = (SCALAR)0;                                           \
        SCALAR cos_beta = (SCALAR)0;                                           \
                                                                               \
        /*                                                                     \
         * The same issue occurs at exact +/-pi/2 sideslip. Force the          \
         * represented lateral endpoint exactly instead of allowing a tiny     \
         * libm cosine residue to manufacture an X-Z projection.               \
         */                                                                    \
        if (beta == half_pi)                                                   \
        {                                                                      \
            sin_beta = (SCALAR)1;                                              \
            cos_beta = (SCALAR)0;                                              \
        }                                                                      \
        else if (beta == -half_pi)                                             \
        {                                                                      \
            sin_beta = (SCALAR)-1;                                             \
            cos_beta = (SCALAR)0;                                              \
        }                                                                      \
        else                                                                   \
        {                                                                      \
            sin_beta = SIN_FN(beta);                                           \
            cos_beta = COS_FN(beta);                                           \
        }                                                                      \
                                                                               \
        if (!isfinite(sin_alpha) || !isfinite(cos_alpha)                       \
            || !isfinite(sin_beta) || !isfinite(cos_beta))                     \
        {                                                                      \
            return BBTC_STATUS_NUMERICAL_FAILURE;                              \
        }                                                                      \
                                                                               \
        const SCALAR direction_x = cos_beta * cos_alpha;                       \
        const SCALAR transverse_y = sin_beta;                                  \
        const SCALAR transverse_z = cos_beta * sin_alpha;                      \
                                                                               \
        if (!isfinite(direction_x) || !isfinite(transverse_y)                  \
            || !isfinite(transverse_z))                                        \
        {                                                                      \
            return BBTC_STATUS_NUMERICAL_FAILURE;                              \
        }                                                                      \
                                                                               \
        const SCALAR transverse_square =                                       \
            transverse_y * transverse_y                                        \
            + transverse_z * transverse_z;                                     \
                                                                               \
        if (!isfinite(transverse_square)                                       \
            || transverse_square < (SCALAR)0)                                  \
        {                                                                      \
            return BBTC_STATUS_NUMERICAL_FAILURE;                              \
        }                                                                      \
                                                                               \
        SCALAR half_incidence_square = (SCALAR)0;                              \
                                                                               \
        /*                                                                     \
         * h2 = (1 - d_x) / 2 is mathematically simple but numerically         \
         * poor near forward flight because d_x may be extremely close to      \
         * one. For d_x >= 0, use:                                             \
         *                                                                     \
         *   h2 = sin(i)^2 / (2 * (1 + cos(i)))                                \
         *                                                                     \
         * where sin(i)^2 is transverse_square and cos(i) is direction_x.      \
         * This preserves tiny nonzero incidence information that direct       \
         * subtraction could erase. For rearward directions subtraction is     \
         * well-conditioned because 1 - d_x is at least one.                   \
         */                                                                    \
        if (direction_x >= (SCALAR)0)                                          \
        {                                                                      \
            const SCALAR denominator =                                         \
                (SCALAR)2 * ((SCALAR)1 + direction_x);                         \
                                                                               \
            if (!isfinite(denominator) || denominator <= (SCALAR)0)            \
                return BBTC_STATUS_NUMERICAL_FAILURE;                          \
                                                                               \
            half_incidence_square = transverse_square / denominator;           \
        }                                                                      \
        else                                                                   \
        {                                                                      \
            half_incidence_square =                                            \
                ((SCALAR)1 - direction_x) / (SCALAR)2;                         \
        }                                                                      \
                                                                               \
        if (!isfinite(half_incidence_square)                                   \
            || half_incidence_square < (SCALAR)0                               \
            || half_incidence_square > (SCALAR)1)                              \
        {                                                                      \
            return BBTC_STATUS_NUMERICAL_FAILURE;                              \
        }                                                                      \
                                                                               \
        const SCALAR transverse_magnitude =                                    \
            HYPOT_FN(transverse_y, transverse_z);                              \
        const SCALAR incidence =                                               \
            ATAN2_FN(transverse_magnitude, direction_x);                       \
                                                                               \
        if (!isfinite(transverse_magnitude) || !isfinite(incidence))           \
            return BBTC_STATUS_NUMERICAL_FAILURE;                              \
                                                                               \
        /*                                                                     \
         * Evaluate the frozen six-coefficient law entirely in local           \
         * storage. No public output is committed until every generated        \
         * coefficient has passed finiteness validation.                       \
         */                                                                    \
        SCALAR force_x =                                                       \
            local_model.zero_incidence_axial_force_coefficient                 \
            + local_model.backward_minus_forward_axial_force_coefficient       \
                * half_incidence_square;                                       \
                                                                               \
        SCALAR force_y =                                                       \
            -local_model.transverse_force_slope_per_rad * transverse_y;        \
        SCALAR force_z =                                                       \
            -local_model.transverse_force_slope_per_rad * transverse_z;        \
        SCALAR pitch_moment =                                                  \
            local_model.transverse_moment_slope_per_rad * transverse_z;        \
        SCALAR yaw_moment =                                                    \
            -local_model.transverse_moment_slope_per_rad * transverse_y;       \
                                                                               \
        if (!isfinite(force_x) || !isfinite(force_y)                           \
            || !isfinite(force_z) || !isfinite(pitch_moment)                   \
            || !isfinite(yaw_moment))                                          \
        {                                                                      \
            return BBTC_STATUS_NUMERICAL_FAILURE;                              \
        }                                                                      \
                                                                               \
        /* Canonicalize all exact generated zeros to positive zero. */         \
        if (force_x == (SCALAR)0)                                              \
            force_x = (SCALAR)0;                                               \
        if (force_y == (SCALAR)0)                                              \
            force_y = (SCALAR)0;                                               \
        if (force_z == (SCALAR)0)                                              \
            force_z = (SCALAR)0;                                               \
        if (pitch_moment == (SCALAR)0)                                         \
            pitch_moment = (SCALAR)0;                                          \
        if (yaw_moment == (SCALAR)0)                                           \
            yaw_moment = (SCALAR)0;                                            \
                                                                               \
        bbtc_applicability_flags_t applicability_flags =                       \
            BBTC_APPLICABILITY_NONE_REPORTED;                                  \
                                                                               \
        if (mach_number < local_model.minimum_calibrated_mach                  \
            || mach_number > local_model.maximum_calibrated_mach               \
            || incidence > local_model.maximum_calibrated_incidence_rad)       \
        {                                                                      \
            applicability_flags |=                                             \
                BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN;                 \
        }                                                                      \
                                                                               \
        const RESULT_T result =                                                \
        {                                                                      \
            .coefficients =                                                    \
            {                                                                  \
                .force_x_coefficient = force_x,                                \
                .force_y_coefficient = force_y,                                \
                .force_z_coefficient = force_z,                                \
                .roll_moment_coefficient = (SCALAR)0,                          \
                .pitch_moment_coefficient = pitch_moment,                      \
                .yaw_moment_coefficient = yaw_moment                           \
            },                                                                 \
            .applicability_flags = applicability_flags                         \
        };                                                                     \
                                                                               \
        *out_result = result;                                                  \
        return BBTC_STATUS_SUCCESS;                                            \
    }


BBTC_EB_DEFINE_BASIC_AERODYNAMIC_MODEL(float,
                                       float,
                                       bbtc_eb_aerodynamic_angles_float_t,
                                       bbtc_eb_basic_aerodynamic_model_float_t,
                                       bbtc_eb_basic_aerodynamic_result_float_t,
                                       sinf,
                                       cosf,
                                       hypotf,
                                       atan2f,
                                       fabsf
)

BBTC_EB_DEFINE_BASIC_AERODYNAMIC_MODEL(double,
                                       double,
                                       bbtc_eb_aerodynamic_angles_double_t,
                                       bbtc_eb_basic_aerodynamic_model_double_t,
                                       bbtc_eb_basic_aerodynamic_result_double_t,
                                       sin,
                                       cos,
                                       hypot,
                                       atan2,
                                       fabs
)

BBTC_EB_DEFINE_BASIC_AERODYNAMIC_MODEL(long_double,
                                       long double,
                                       bbtc_eb_aerodynamic_angles_long_double_t,
                                       bbtc_eb_basic_aerodynamic_model_long_double_t,
                                       bbtc_eb_basic_aerodynamic_result_long_double_t,
                                       sinl,
                                       cosl,
                                       hypotl,
                                       atan2l,
                                       fabsl
)

#undef BBTC_EB_DEFINE_BASIC_AERODYNAMIC_MODEL
