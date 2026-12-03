/**
 * @file
 * @brief EB3.1 body-frame projectile-relative-air transformation.
 *
 * The implementation preserves the EB2.1 projectile-minus-air sign convention
 * and performs only a coordinate transformation from world/reference axes into
 * canonical BBTC projectile body axes.
 */

#include <bbtc/external_ballistics/body_relative_air.h>

#include "math_internal.h"

#include <float.h>
#include <math.h>
#include <stddef.h>


#define BBTC_EB_DEFINE_BODY_RELATIVE_AIR_HELPERS(                         \
    SUFFIX, SCALAR, FABS_FN                                               \
)                                                                         \
    static SCALAR                                                         \
    bbtc_eb_body_relative_air_clamp_unit_##SUFFIX(SCALAR value)          \
    {                                                                     \
        if (value > (SCALAR)1)                                            \
            return (SCALAR)1;                                             \
                                                                          \
        if (value < (SCALAR)-1)                                           \
            return (SCALAR)-1;                                            \
                                                                          \
        return value;                                                     \
    }                                                                     \
                                                                          \
    static bbtc_status_e                                                  \
    bbtc_eb_body_relative_air_sum3_##SUFFIX(                              \
        SCALAR first,                                                     \
        SCALAR second,                                                    \
        SCALAR third,                                                     \
        SCALAR* const output                                              \
    )                                                                     \
    {                                                                     \
        const SCALAR terms[3] = { first, second, third };                 \
        size_t pair_i = 0;                                                \
        size_t pair_j = 1;                                                \
        size_t remaining = 2;                                             \
        SCALAR best_score = (SCALAR)-1;                                   \
                                                                          \
        for (size_t i = 0; i < 3; ++i)                                   \
        {                                                                 \
            for (size_t j = i + 1; j < 3; ++j)                           \
            {                                                             \
                const int opposite_signs =                                \
                    (terms[i] < (SCALAR)0                                 \
                        && terms[j] > (SCALAR)0)                           \
                    || (terms[i] > (SCALAR)0                              \
                        && terms[j] < (SCALAR)0);                          \
                                                                          \
                if (!opposite_signs)                                      \
                    continue;                                             \
                                                                          \
                const SCALAR abs_i = FABS_FN(terms[i]);                   \
                const SCALAR abs_j = FABS_FN(terms[j]);                   \
                const SCALAR score = abs_i < abs_j ? abs_i : abs_j;      \
                                                                          \
                if (score > best_score)                                   \
                {                                                         \
                    pair_i = i;                                           \
                    pair_j = j;                                           \
                    remaining = 3 - i - j;                                \
                    best_score = score;                                   \
                }                                                         \
            }                                                             \
        }                                                                 \
                                                                          \
        if (best_score < (SCALAR)0)                                       \
        {                                                                 \
            const SCALAR abs_0 = FABS_FN(terms[0]);                       \
            const SCALAR abs_1 = FABS_FN(terms[1]);                       \
            const SCALAR abs_2 = FABS_FN(terms[2]);                       \
                                                                          \
            if (abs_0 >= abs_1 && abs_0 >= abs_2)                        \
            {                                                             \
                pair_i = 1;                                               \
                pair_j = 2;                                               \
                remaining = 0;                                            \
            }                                                             \
            else if (abs_1 >= abs_0 && abs_1 >= abs_2)                   \
            {                                                             \
                pair_i = 0;                                               \
                pair_j = 2;                                               \
                remaining = 1;                                            \
            }                                                             \
            else                                                          \
            {                                                             \
                pair_i = 0;                                               \
                pair_j = 1;                                               \
                remaining = 2;                                            \
            }                                                             \
        }                                                                 \
                                                                          \
        const SCALAR partial = terms[pair_i] + terms[pair_j];            \
                                                                          \
        if (!isfinite(partial))                                           \
            return BBTC_STATUS_NUMERICAL_FAILURE;                         \
                                                                          \
        const SCALAR result = partial + terms[remaining];                 \
                                                                          \
        if (!isfinite(result))                                            \
            return BBTC_STATUS_NUMERICAL_FAILURE;                         \
                                                                          \
        *output = result;                                                 \
        return BBTC_STATUS_SUCCESS;                                       \
    }

BBTC_EB_DEFINE_BODY_RELATIVE_AIR_HELPERS(float, float, fabsf)
BBTC_EB_DEFINE_BODY_RELATIVE_AIR_HELPERS(double, double, fabs)
BBTC_EB_DEFINE_BODY_RELATIVE_AIR_HELPERS(long_double, long double, fabsl)


#define BBTC_EB_DEFINE_BODY_RELATIVE_AIR_EVALUATOR(                       \
    SUFFIX, SCALAR, VEC_T, QUAT_T, FABS_FN, QUAT_NORM_FN,                \
    QUAT_NORMALIZE_FN, QUAT_CONJUGATE_FN, QUAT_ROTATE_FN                 \
)                                                                         \
    bbtc_status_e                                                         \
    bbtc_eb_body_relative_air_evaluate_##SUFFIX(                          \
        const QUAT_T* const orientation_world_from_body,                  \
        const VEC_T* const                                                \
            projectile_relative_to_air_velocity_world_m_per_s,            \
        VEC_T* const                                                      \
            out_projectile_relative_to_air_velocity_body_m_per_s          \
    )                                                                     \
    {                                                                     \
        if (out_projectile_relative_to_air_velocity_body_m_per_s == NULL) \
            return BBTC_STATUS_INVALID_ARGUMENT;                          \
                                                                          \
        if (orientation_world_from_body == NULL                           \
            || projectile_relative_to_air_velocity_world_m_per_s == NULL) \
        {                                                                 \
            *out_projectile_relative_to_air_velocity_body_m_per_s =       \
                (VEC_T){0};                                               \
            return BBTC_STATUS_INVALID_ARGUMENT;                          \
        }                                                                 \
                                                                          \
        const QUAT_T orientation = *orientation_world_from_body;          \
        const VEC_T relative_air_world =                                  \
            *projectile_relative_to_air_velocity_world_m_per_s;           \
                                                                          \
        *out_projectile_relative_to_air_velocity_body_m_per_s =           \
            (VEC_T){0};                                                   \
                                                                          \
        const SCALAR input_values[] =                                     \
        {                                                                 \
            orientation.x,                                                \
            orientation.y,                                                \
            orientation.z,                                                \
            orientation.w,                                                \
            relative_air_world.x,                                         \
            relative_air_world.y,                                         \
            relative_air_world.z                                          \
        };                                                                \
                                                                          \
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
        const SCALAR orientation_norm = QUAT_NORM_FN(orientation);        \
        const SCALAR orientation_norm_squared =                           \
            orientation_norm * orientation_norm;                          \
        const SCALAR unit_tolerance =                                     \
            (SCALAR)(64.0f * FLT_EPSILON);                               \
                                                                          \
        if (FABS_FN(orientation_norm_squared - (SCALAR)1)                \
            > unit_tolerance)                                             \
        {                                                                 \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                            \
        }                                                                 \
                                                                          \
        QUAT_T normalized_orientation = {0};                              \
        const bbtc_status_e normalize_status =                            \
            QUAT_NORMALIZE_FN(                                            \
                &orientation,                                             \
                &normalized_orientation                                   \
            );                                                            \
                                                                          \
        if (normalize_status != BBTC_STATUS_SUCCESS)                      \
            return BBTC_STATUS_NUMERICAL_FAILURE;                         \
                                                                          \
        const QUAT_T body_from_world =                                    \
            QUAT_CONJUGATE_FN(normalized_orientation);                    \
                                                                          \
        if (relative_air_world.x == (SCALAR)0                            \
            && relative_air_world.y == (SCALAR)0                         \
            && relative_air_world.z == (SCALAR)0)                        \
        {                                                                 \
            return BBTC_STATUS_SUCCESS;                                   \
        }                                                                 \
                                                                          \
        const VEC_T world_x_in_body = QUAT_ROTATE_FN(                     \
            body_from_world,                                              \
            ((VEC_T){ .x = (SCALAR)1 })                                  \
        );                                                                \
        const VEC_T world_y_in_body = QUAT_ROTATE_FN(                     \
            body_from_world,                                              \
            ((VEC_T){ .y = (SCALAR)1 })                                  \
        );                                                                \
        const VEC_T world_z_in_body = QUAT_ROTATE_FN(                     \
            body_from_world,                                              \
            ((VEC_T){ .z = (SCALAR)1 })                                  \
        );                                                                \
                                                                          \
        const SCALAR basis_values[] =                                     \
        {                                                                 \
            world_x_in_body.x, world_x_in_body.y, world_x_in_body.z,      \
            world_y_in_body.x, world_y_in_body.y, world_y_in_body.z,      \
            world_z_in_body.x, world_z_in_body.y, world_z_in_body.z       \
        };                                                                \
                                                                          \
        for (size_t i = 0;                                                \
             i < sizeof(basis_values) / sizeof(basis_values[0]);          \
             ++i)                                                         \
        {                                                                 \
            if (!isfinite(basis_values[i]))                               \
                return BBTC_STATUS_NUMERICAL_FAILURE;                     \
        }                                                                 \
                                                                          \
        const VEC_T x_basis =                                             \
        {                                                                 \
            bbtc_eb_body_relative_air_clamp_unit_##SUFFIX(                \
                world_x_in_body.x),                                       \
            bbtc_eb_body_relative_air_clamp_unit_##SUFFIX(                \
                world_x_in_body.y),                                       \
            bbtc_eb_body_relative_air_clamp_unit_##SUFFIX(                \
                world_x_in_body.z)                                        \
        };                                                                \
        const VEC_T y_basis =                                             \
        {                                                                 \
            bbtc_eb_body_relative_air_clamp_unit_##SUFFIX(                \
                world_y_in_body.x),                                       \
            bbtc_eb_body_relative_air_clamp_unit_##SUFFIX(                \
                world_y_in_body.y),                                       \
            bbtc_eb_body_relative_air_clamp_unit_##SUFFIX(                \
                world_y_in_body.z)                                        \
        };                                                                \
        const VEC_T z_basis =                                             \
        {                                                                 \
            bbtc_eb_body_relative_air_clamp_unit_##SUFFIX(                \
                world_z_in_body.x),                                       \
            bbtc_eb_body_relative_air_clamp_unit_##SUFFIX(                \
                world_z_in_body.y),                                       \
            bbtc_eb_body_relative_air_clamp_unit_##SUFFIX(                \
                world_z_in_body.z)                                        \
        };                                                                \
                                                                          \
        VEC_T result = {0};                                               \
                                                                          \
        if (bbtc_eb_body_relative_air_sum3_##SUFFIX(                      \
                x_basis.x * relative_air_world.x,                          \
                y_basis.x * relative_air_world.y,                          \
                z_basis.x * relative_air_world.z,                          \
                &result.x                                                 \
            ) != BBTC_STATUS_SUCCESS)                                     \
        {                                                                 \
            return BBTC_STATUS_NUMERICAL_FAILURE;                         \
        }                                                                 \
                                                                          \
        if (bbtc_eb_body_relative_air_sum3_##SUFFIX(                      \
                x_basis.y * relative_air_world.x,                          \
                y_basis.y * relative_air_world.y,                          \
                z_basis.y * relative_air_world.z,                          \
                &result.y                                                 \
            ) != BBTC_STATUS_SUCCESS)                                     \
        {                                                                 \
            return BBTC_STATUS_NUMERICAL_FAILURE;                         \
        }                                                                 \
                                                                          \
        if (bbtc_eb_body_relative_air_sum3_##SUFFIX(                      \
                x_basis.z * relative_air_world.x,                          \
                y_basis.z * relative_air_world.y,                          \
                z_basis.z * relative_air_world.z,                          \
                &result.z                                                 \
            ) != BBTC_STATUS_SUCCESS)                                     \
        {                                                                 \
            return BBTC_STATUS_NUMERICAL_FAILURE;                         \
        }                                                                 \
                                                                          \
        *out_projectile_relative_to_air_velocity_body_m_per_s = result;   \
        return BBTC_STATUS_SUCCESS;                                       \
    }

BBTC_EB_DEFINE_BODY_RELATIVE_AIR_EVALUATOR(
    float,
    float,
    bbtc_eb_vec3_float_t,
    bbtc_eb_quat_float_t,
    fabsf,
    bbtc_eb_internal_quat_norm_float,
    bbtc_eb_internal_quat_normalize_float,
    bbtc_eb_internal_quat_conjugate_float,
    bbtc_eb_internal_quat_rotate_vec3_float
)

BBTC_EB_DEFINE_BODY_RELATIVE_AIR_EVALUATOR(
    double,
    double,
    bbtc_eb_vec3_double_t,
    bbtc_eb_quat_double_t,
    fabs,
    bbtc_eb_internal_quat_norm_double,
    bbtc_eb_internal_quat_normalize_double,
    bbtc_eb_internal_quat_conjugate_double,
    bbtc_eb_internal_quat_rotate_vec3_double
)

BBTC_EB_DEFINE_BODY_RELATIVE_AIR_EVALUATOR(
    long_double,
    long double,
    bbtc_eb_vec3_long_double_t,
    bbtc_eb_quat_long_double_t,
    fabsl,
    bbtc_eb_internal_quat_norm_long_double,
    bbtc_eb_internal_quat_normalize_long_double,
    bbtc_eb_internal_quat_conjugate_long_double,
    bbtc_eb_internal_quat_rotate_vec3_long_double
)

#undef BBTC_EB_DEFINE_BODY_RELATIVE_AIR_EVALUATOR
#undef BBTC_EB_DEFINE_BODY_RELATIVE_AIR_HELPERS
