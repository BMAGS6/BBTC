/**
 * @file
 * @brief EB2.2 constant-drag-coefficient aerodynamic force evaluation.
 *
 * The public force model is:
 *
 *   D      = q * C_D * A_ref
 *   F_drag = -D * v_PA / |v_PA|
 *
 * The implementation preserves native float, double, and long-double
 * arithmetic independently. Drag magnitude uses frexp/scalbn decomposition so
 * a poor multiplication order cannot create avoidable intermediate overflow or
 * underflow.
 */

#include <bbtc/external_ballistics/constant_drag.h>

#include <limits.h>
#include <math.h>
#include <stddef.h>


#define BBTC_EB_DEFINE_CONSTANT_DRAG_MODEL_VALIDATOR(SUFFIX, SCALAR, MODEL_T) \
    bbtc_status_e                                                          \
    bbtc_eb_constant_drag_model_validate_##SUFFIX(                         \
        const MODEL_T* const model                                         \
    )                                                                      \
    {                                                                      \
        if (model == NULL)                                                 \
            return BBTC_STATUS_INVALID_ARGUMENT;                           \
                                                                           \
        if (isnan(model->drag_coefficient))                                \
            return BBTC_STATUS_NAN_INPUT;                                  \
                                                                           \
        if (isinf(model->drag_coefficient))                                \
            return BBTC_STATUS_NONFINITE_INPUT;                            \
                                                                           \
        if (model->drag_coefficient < (SCALAR)0)                           \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                             \
                                                                           \
        return BBTC_STATUS_SUCCESS;                                        \
    }

BBTC_EB_DEFINE_CONSTANT_DRAG_MODEL_VALIDATOR(
    float,
    float,
    bbtc_eb_constant_drag_model_float_t
)

BBTC_EB_DEFINE_CONSTANT_DRAG_MODEL_VALIDATOR(
    double,
    double,
    bbtc_eb_constant_drag_model_double_t
)

BBTC_EB_DEFINE_CONSTANT_DRAG_MODEL_VALIDATOR(
    long_double,
    long double,
    bbtc_eb_constant_drag_model_long_double_t
)

#undef BBTC_EB_DEFINE_CONSTANT_DRAG_MODEL_VALIDATOR


/**
 * @brief Define one native-family robust positive three-factor product.
 *
 * All three inputs are positive and finite before this helper is called.
 * Their frexp significands lie in [0.5, 1), so the significand product lies in
 * [0.125, 1) and cannot itself overflow or underflow. The combined power of
 * two is applied once.
 */
#define BBTC_EB_DEFINE_DRAG_MAGNITUDE_HELPER(                              \
    SUFFIX, SCALAR, FREXP_FN, SCALBN_FN                                   \
)                                                                          \
    static bbtc_status_e                                                   \
    bbtc_eb_constant_drag_magnitude_##SUFFIX(                              \
        SCALAR dynamic_pressure_pa,                                        \
        SCALAR drag_coefficient,                                           \
        SCALAR reference_area_m2,                                          \
        SCALAR* const out_drag_magnitude_n                                 \
    )                                                                      \
    {                                                                      \
        int pressure_exponent = 0;                                         \
        int coefficient_exponent = 0;                                      \
        int area_exponent = 0;                                             \
                                                                           \
        const SCALAR pressure_fraction =                                   \
            FREXP_FN(dynamic_pressure_pa, &pressure_exponent);             \
        const SCALAR coefficient_fraction =                                \
            FREXP_FN(drag_coefficient, &coefficient_exponent);             \
        const SCALAR area_fraction =                                       \
            FREXP_FN(reference_area_m2, &area_exponent);                   \
                                                                           \
        const SCALAR magnitude_fraction =                                  \
            pressure_fraction * coefficient_fraction * area_fraction;      \
                                                                           \
        const long long magnitude_exponent =                               \
            (long long)pressure_exponent                                   \
            + (long long)coefficient_exponent                              \
            + (long long)area_exponent;                                    \
                                                                           \
        if (magnitude_exponent > (long long)INT_MAX)                       \
            return BBTC_STATUS_NUMERICAL_FAILURE;                          \
                                                                           \
        if (magnitude_exponent < (long long)INT_MIN)                       \
        {                                                                  \
            *out_drag_magnitude_n = (SCALAR)0;                             \
            return BBTC_STATUS_SUCCESS;                                    \
        }                                                                  \
                                                                           \
        const SCALAR drag_magnitude_n =                                    \
            SCALBN_FN(magnitude_fraction, (int)magnitude_exponent);        \
                                                                           \
        if (!isfinite(drag_magnitude_n))                                   \
            return BBTC_STATUS_NUMERICAL_FAILURE;                          \
                                                                           \
        *out_drag_magnitude_n = drag_magnitude_n;                          \
        return BBTC_STATUS_SUCCESS;                                        \
    }

BBTC_EB_DEFINE_DRAG_MAGNITUDE_HELPER(float, float, frexpf, scalbnf)
BBTC_EB_DEFINE_DRAG_MAGNITUDE_HELPER(double, double, frexp, scalbn)
BBTC_EB_DEFINE_DRAG_MAGNITUDE_HELPER(
    long_double,
    long double,
    frexpl,
    scalbnl
)

#undef BBTC_EB_DEFINE_DRAG_MAGNITUDE_HELPER


#define BBTC_EB_DEFINE_CONSTANT_DRAG_EVALUATOR(                            \
    SUFFIX, SCALAR, MODEL_T, RELATIVE_AIR_T, FORCE_MOMENT_T, HYPOT_FN     \
)                                                                          \
    bbtc_status_e                                                          \
    bbtc_eb_constant_drag_evaluate_##SUFFIX(                               \
        SCALAR reference_area_m2,                                          \
        const MODEL_T* const model,                                        \
        const RELATIVE_AIR_T* const relative_air,                          \
        FORCE_MOMENT_T* const out_force_moment                             \
    )                                                                      \
    {                                                                      \
        if (out_force_moment == NULL)                                      \
            return BBTC_STATUS_INVALID_ARGUMENT;                           \
                                                                           \
        *out_force_moment = (FORCE_MOMENT_T){0};                           \
                                                                           \
        if (model == NULL || relative_air == NULL)                         \
            return BBTC_STATUS_INVALID_ARGUMENT;                           \
                                                                           \
        const SCALAR input_values[] =                                      \
        {                                                                  \
            reference_area_m2,                                             \
            model->drag_coefficient,                                       \
            relative_air                                                   \
                ->projectile_relative_to_air_velocity_world_m_per_s.x,     \
            relative_air                                                   \
                ->projectile_relative_to_air_velocity_world_m_per_s.y,     \
            relative_air                                                   \
                ->projectile_relative_to_air_velocity_world_m_per_s.z,     \
            relative_air->projectile_relative_to_air_speed_m_per_s,        \
            relative_air->mach_number,                                     \
            relative_air->dynamic_pressure_pa                              \
        };                                                                 \
                                                                           \
        for (size_t i = 0;                                                 \
             i < sizeof(input_values) / sizeof(input_values[0]);           \
             ++i)                                                          \
        {                                                                  \
            if (isnan(input_values[i]))                                    \
                return BBTC_STATUS_NAN_INPUT;                              \
        }                                                                  \
                                                                           \
        for (size_t i = 0;                                                 \
             i < sizeof(input_values) / sizeof(input_values[0]);           \
             ++i)                                                          \
        {                                                                  \
            if (isinf(input_values[i]))                                    \
                return BBTC_STATUS_NONFINITE_INPUT;                        \
        }                                                                  \
                                                                           \
        if (reference_area_m2 <= (SCALAR)0)                               \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                             \
                                                                           \
        const bbtc_status_e model_status =                                 \
            bbtc_eb_constant_drag_model_validate_##SUFFIX(model);          \
                                                                           \
        if (model_status != BBTC_STATUS_SUCCESS)                           \
            return model_status;                                           \
                                                                           \
        if (relative_air->projectile_relative_to_air_speed_m_per_s         \
                < (SCALAR)0                                                \
            || relative_air->mach_number < (SCALAR)0                       \
            || relative_air->dynamic_pressure_pa < (SCALAR)0)             \
        {                                                                  \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                             \
        }                                                                  \
                                                                           \
        const SCALAR xy_norm = HYPOT_FN(                                   \
            relative_air                                                   \
                ->projectile_relative_to_air_velocity_world_m_per_s.x,     \
            relative_air                                                   \
                ->projectile_relative_to_air_velocity_world_m_per_s.y      \
        );                                                                 \
        const SCALAR direction_magnitude = HYPOT_FN(                       \
            xy_norm,                                                       \
            relative_air                                                   \
                ->projectile_relative_to_air_velocity_world_m_per_s.z      \
        );                                                                 \
                                                                           \
        if (!isfinite(direction_magnitude))                                \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                             \
                                                                           \
        if (direction_magnitude == (SCALAR)0)                              \
        {                                                                  \
            if (relative_air->projectile_relative_to_air_speed_m_per_s     \
                    != (SCALAR)0                                           \
                || relative_air->mach_number != (SCALAR)0                  \
                || relative_air->dynamic_pressure_pa != (SCALAR)0)         \
            {                                                              \
                return BBTC_STATUS_OUTSIDE_DOMAIN;                         \
            }                                                              \
        }                                                                  \
        else if (relative_air->projectile_relative_to_air_speed_m_per_s    \
                 <= (SCALAR)0)                                             \
        {                                                                  \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                             \
        }                                                                  \
                                                                           \
        if (model->drag_coefficient == (SCALAR)0                           \
            || relative_air->dynamic_pressure_pa == (SCALAR)0             \
            || direction_magnitude == (SCALAR)0)                           \
        {                                                                  \
            return BBTC_STATUS_SUCCESS;                                    \
        }                                                                  \
                                                                           \
        SCALAR drag_magnitude_n = (SCALAR)0;                               \
        const bbtc_status_e magnitude_status =                             \
            bbtc_eb_constant_drag_magnitude_##SUFFIX(                      \
                relative_air->dynamic_pressure_pa,                         \
                model->drag_coefficient,                                   \
                reference_area_m2,                                         \
                &drag_magnitude_n                                          \
            );                                                             \
                                                                           \
        if (magnitude_status != BBTC_STATUS_SUCCESS)                       \
            return magnitude_status;                                       \
                                                                           \
        if (drag_magnitude_n == (SCALAR)0)                                 \
            return BBTC_STATUS_SUCCESS;                                    \
                                                                           \
        FORCE_MOMENT_T result = {0};                                       \
                                                                           \
        const SCALAR direction_x =                                         \
            relative_air                                                   \
                ->projectile_relative_to_air_velocity_world_m_per_s.x      \
            / direction_magnitude;                                         \
        const SCALAR direction_y =                                         \
            relative_air                                                   \
                ->projectile_relative_to_air_velocity_world_m_per_s.y      \
            / direction_magnitude;                                         \
        const SCALAR direction_z =                                         \
            relative_air                                                   \
                ->projectile_relative_to_air_velocity_world_m_per_s.z      \
            / direction_magnitude;                                         \
                                                                           \
        result.applied_force_reference_n.x = -drag_magnitude_n * direction_x;\
        result.applied_force_reference_n.y = -drag_magnitude_n * direction_y;\
        result.applied_force_reference_n.z = -drag_magnitude_n * direction_z;\
                                                                           \
        if (!isfinite(result.applied_force_reference_n.x)                  \
            || !isfinite(result.applied_force_reference_n.y)               \
            || !isfinite(result.applied_force_reference_n.z))              \
        {                                                                  \
            return BBTC_STATUS_NUMERICAL_FAILURE;                          \
        }                                                                  \
                                                                           \
        *out_force_moment = result;                                        \
        return BBTC_STATUS_SUCCESS;                                        \
    }

BBTC_EB_DEFINE_CONSTANT_DRAG_EVALUATOR(
    float,
    float,
    bbtc_eb_constant_drag_model_float_t,
    bbtc_eb_relative_air_float_t,
    bbtc_eb_force_moment_float_t,
    hypotf
)

BBTC_EB_DEFINE_CONSTANT_DRAG_EVALUATOR(
    double,
    double,
    bbtc_eb_constant_drag_model_double_t,
    bbtc_eb_relative_air_double_t,
    bbtc_eb_force_moment_double_t,
    hypot
)

BBTC_EB_DEFINE_CONSTANT_DRAG_EVALUATOR(
    long_double,
    long double,
    bbtc_eb_constant_drag_model_long_double_t,
    bbtc_eb_relative_air_long_double_t,
    bbtc_eb_force_moment_long_double_t,
    hypotl
)

#undef BBTC_EB_DEFINE_CONSTANT_DRAG_EVALUATOR
