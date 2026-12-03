/**
 * @file
 * @brief EB3.4 dimensional aerodynamic force/moment evaluation.
 *
 * This translation unit deliberately keeps the EB3.4 primitive narrow.
 * Upstream code is responsible for obtaining dynamic pressure and evaluating
 * aerodynamic coefficients. EB3.4 accepts those already-derived quantities,
 * applies the frozen dimensional normalizations, rotates aerodynamic force
 * from body axes into the active reference frame, and emits the existing B8
 * force/moment record.
 *
 * Several operations below are more careful than straightforward source-code
 * translations of the mathematical equations:
 *
 * - dimensional products are evaluated through exponent decomposition so a
 *   representable q*S*C or q*S*d*C result is not lost merely because an
 *   intermediate q*S or q*S*d product overflowed or underflowed;
 * - accepted quaternions are normalized locally before a nonzero force is
 *   rotated;
 * - rotated unit-basis components receive only the explicitly contracted
 *   native-family roundoff clamp;
 * - each three-term reference-force component preferentially sums cancelling
 *   terms first; and
 * - caller output is transactional and committed exactly once.
 *
 * None of these numerical safeguards change the physical equations.
 */

#include <bbtc/external_ballistics/aerodynamic_force_moment.h>

#include "math_internal.h"

#include <float.h>
#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>


/**
 * @brief Generate native-family private helpers used by EB3.4.
 *
 * The helpers are generated from one definition to prevent float, double, and
 * long-double behavior from drifting apart while retaining genuinely native
 * scalar operations.
 *
 * RANGE-SAFE PRODUCT
 * ------------------
 *
 * `bbtc_eb_aerodynamic_load_product_*()` receives between one and four finite
 * factors. Each nonzero factor is decomposed with the matching `frexp*`
 * operation:
 *
 *     factor = mantissa * 2^exponent
 *
 * where the absolute mantissa lies in [0.5, 1).
 *
 * With at most four factors, multiplying only the mantissas cannot overflow or
 * underflow: their absolute product lies in [1/16, 1). Exponents are accumulated
 * independently and a single matching `scalbn*` reconstructs the final native
 * result.
 *
 * This is important for expressions such as:
 *
 *     DBL_MAX * 2.0 * 0.25
 *
 * whose final value is representable even though the naive intermediate
 * `DBL_MAX * 2.0` is not.
 *
 * Exact-zero factors return canonical +0 immediately. Final underflow to zero
 * is successful by contract. Final infinity means the required body-load
 * component is not finitely representable and is therefore numerical failure.
 *
 * CANCELLATION-AWARE SUM
 * ----------------------
 *
 * Rotation creates three finite contributions for each reference-frame force
 * component. The summation helper preferentially selects the opposite-sign
 * pair with the greatest cancellation potential before adding the remaining
 * term. This mirrors the strategy already established by EB3.1 and prevents a
 * gratuitous same-sign intermediate overflow when a representable cancellation
 * exists.
 */
#define BBTC_EB_DEFINE_AERODYNAMIC_FORCE_MOMENT_HELPERS(                  \
    SUFFIX, SCALAR, FABS_FN, FREXP_FN, SCALBN_FN, EPSILON                \
)                                                                         \
    static bbtc_status_e                                                  \
    bbtc_eb_aerodynamic_load_product_##SUFFIX(                            \
        const SCALAR* const factors,                                      \
        const size_t factor_count,                                        \
        SCALAR* const output                                              \
    )                                                                     \
    {                                                                     \
        SCALAR mantissa_product = (SCALAR)1;                              \
        int negative = 0;                                                 \
        intmax_t exponent_sum = 0;                                        \
                                                                          \
        for (size_t i = 0; i < factor_count; ++i)                        \
        {                                                                 \
            const SCALAR factor = factors[i];                             \
                                                                          \
            if (factor == (SCALAR)0)                                     \
            {                                                             \
                *output = (SCALAR)0;                                     \
                return BBTC_STATUS_SUCCESS;                               \
            }                                                             \
                                                                          \
            if (signbit(factor))                                         \
                negative = !negative;                                     \
                                                                          \
            int exponent = 0;                                             \
            const SCALAR mantissa = FREXP_FN(FABS_FN(factor), &exponent);\
                                                                          \
            mantissa_product *= mantissa;                                \
            exponent_sum += (intmax_t)exponent;                           \
        }                                                                 \
                                                                          \
        /*                                                                 \
         * Re-normalize the bounded mantissa product once so scalbn receives \
         * an ordinary native mantissa and the complete combined exponent.  \
         */                                                               \
        int normalization_exponent = 0;                                   \
        mantissa_product = FREXP_FN(                                      \
            mantissa_product,                                             \
            &normalization_exponent                                       \
        );                                                                \
        exponent_sum += (intmax_t)normalization_exponent;                 \
                                                                          \
        /*                                                                 \
         * scalbn takes an int exponent. A larger positive combined exponent \
         * cannot describe a finite value in a family whose frexp exponent   \
         * itself is int-valued. A sufficiently negative exponent represents \
         * unavoidable final underflow, which EB3.4 defines as success.      \
         */                                                               \
        if (exponent_sum > (intmax_t)INT_MAX)                             \
            return BBTC_STATUS_NUMERICAL_FAILURE;                         \
                                                                          \
        if (exponent_sum < (intmax_t)INT_MIN)                             \
        {                                                                 \
            *output = (SCALAR)0;                                         \
            return BBTC_STATUS_SUCCESS;                                   \
        }                                                                 \
                                                                          \
        SCALAR result = SCALBN_FN(                                        \
            mantissa_product,                                             \
            (int)exponent_sum                                             \
        );                                                                \
                                                                          \
        if (!isfinite(result))                                            \
            return BBTC_STATUS_NUMERICAL_FAILURE;                         \
                                                                          \
        if (result == (SCALAR)0)                                         \
        {                                                                 \
            *output = (SCALAR)0;                                         \
            return BBTC_STATUS_SUCCESS;                                   \
        }                                                                 \
                                                                          \
        if (negative)                                                     \
            result = -result;                                             \
                                                                          \
        *output = result;                                                 \
        return BBTC_STATUS_SUCCESS;                                       \
    }                                                                     \
                                                                          \
    static bbtc_status_e                                                  \
    bbtc_eb_aerodynamic_basis_component_##SUFFIX(                         \
        const SCALAR generated_value,                                     \
        SCALAR* const output                                              \
    )                                                                     \
    {                                                                     \
        if (!isfinite(generated_value))                                   \
            return BBTC_STATUS_NUMERICAL_FAILURE;                         \
                                                                          \
        const SCALAR tolerance =                                          \
            (SCALAR)64 * (SCALAR)(EPSILON);                              \
                                                                          \
        if (generated_value > (SCALAR)1)                                 \
        {                                                                 \
            if (generated_value > (SCALAR)1 + tolerance)                 \
                return BBTC_STATUS_NUMERICAL_FAILURE;                     \
                                                                          \
            *output = (SCALAR)1;                                         \
            return BBTC_STATUS_SUCCESS;                                   \
        }                                                                 \
                                                                          \
        if (generated_value < (SCALAR)-1)                                \
        {                                                                 \
            if (generated_value < (SCALAR)-1 - tolerance)                \
                return BBTC_STATUS_NUMERICAL_FAILURE;                     \
                                                                          \
            *output = (SCALAR)-1;                                        \
            return BBTC_STATUS_SUCCESS;                                   \
        }                                                                 \
                                                                          \
        *output = generated_value;                                        \
        return BBTC_STATUS_SUCCESS;                                       \
    }                                                                     \
                                                                          \
    static bbtc_status_e                                                  \
    bbtc_eb_aerodynamic_sum3_##SUFFIX(                                    \
        const SCALAR first,                                               \
        const SCALAR second,                                              \
        const SCALAR third,                                               \
        SCALAR* const output                                              \
    )                                                                     \
    {                                                                     \
        const SCALAR terms[3] = { first, second, third };                 \
        size_t pair_i = 0;                                                \
        size_t pair_j = 1;                                                \
        size_t remaining = 2;                                             \
        SCALAR best_score = (SCALAR)-1;                                   \
                                                                          \
        /*                                                                 \
         * Prefer the opposite-sign pair that can cancel the largest common \
         * magnitude. This reduces the chance that a same-sign partial sum    \
         * overflows before a later opposite term brings the mathematical     \
         * result back into range.                                            \
         */                                                               \
        for (size_t i = 0; i < 3; ++i)                                   \
        {                                                                 \
            for (size_t j = i + 1; j < 3; ++j)                           \
            {                                                             \
                const int opposite_signs =                                \
                    (terms[i] < (SCALAR)0 && terms[j] > (SCALAR)0)       \
                    || (terms[i] > (SCALAR)0 && terms[j] < (SCALAR)0);   \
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
        /*                                                                 \
         * If there is no opposite-sign pair, combine the two smaller terms \
         * first. This delays the largest-magnitude contribution and mirrors \
         * the deterministic EB3.1 summation policy.                       \
         */                                                               \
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

BBTC_EB_DEFINE_AERODYNAMIC_FORCE_MOMENT_HELPERS(float,
                                                float,
                                                fabsf,
                                                frexpf,
                                                scalbnf,
                                                FLT_EPSILON
)

BBTC_EB_DEFINE_AERODYNAMIC_FORCE_MOMENT_HELPERS(double,
                                                double,
                                                fabs,
                                                frexp,
                                                scalbn,
                                                DBL_EPSILON
)

BBTC_EB_DEFINE_AERODYNAMIC_FORCE_MOMENT_HELPERS(long_double,
                                                long double,
                                                fabsl,
                                                frexpl,
                                                scalbnl,
                                                LDBL_EPSILON
)


/**
 * @brief Generate one complete EB3.4 evaluator family.
 *
 * The evaluation sequence is intentionally written in the same order as the
 * accepted contract:
 *
 * 1. pointer validation;
 * 2. complete local copies of caller-owned records;
 * 3. transactional zeroing of caller output;
 * 4. global NaN pass;
 * 5. global infinity pass;
 * 6. scalar-domain checks;
 * 7. orientation-domain acceptance;
 * 8. mandatory zero-pressure fast path;
 * 9. local quaternion normalization;
 * 10. range-aware body-load dimensionalization;
 * 11. robust body-to-reference force rotation;
 * 12. exact-zero canonicalization; and
 * 13. one final output commit.
 *
 * No model-specific assumptions about drag direction, stability, axisymmetry,
 * or coefficient sign are present here.
 */
#define BBTC_EB_DEFINE_AERODYNAMIC_FORCE_MOMENT_EVALUATOR(                \
    SUFFIX, SCALAR, VEC_T, QUAT_T, COEFF_T, FORCE_MOMENT_T, FABS_FN,    \
    QUAT_NORM_FN, QUAT_NORMALIZE_FN, QUAT_ROTATE_FN                      \
)                                                                         \
    bbtc_status_e                                                         \
    bbtc_eb_aerodynamic_force_moment_evaluate_##SUFFIX(                  \
        const SCALAR dynamic_pressure_pa,                                 \
        const SCALAR reference_area_m2,                                   \
        const SCALAR reference_diameter_m,                                \
        const QUAT_T* const orientation_world_from_body,                  \
        const COEFF_T* const aerodynamic_coefficients,                    \
        FORCE_MOMENT_T* const out_force_moment                            \
    )                                                                     \
    {                                                                     \
        if (out_force_moment == NULL)                                     \
            return BBTC_STATUS_INVALID_ARGUMENT;                          \
                                                                          \
        if (orientation_world_from_body == NULL                           \
            || aerodynamic_coefficients == NULL)                          \
        {                                                                 \
            *out_force_moment = (FORCE_MOMENT_T){0};                     \
            return BBTC_STATUS_INVALID_ARGUMENT;                          \
        }                                                                 \
                                                                          \
        /*                                                                 \
         * Local copies make the API safe against ordinary caller aliasing   \
         * and guarantee that clearing the destination cannot destroy input   \
         * values that have not yet been inspected.                          \
         */                                                               \
        const QUAT_T orientation = *orientation_world_from_body;          \
        const COEFF_T coefficients = *aerodynamic_coefficients;           \
                                                                          \
        *out_force_moment = (FORCE_MOMENT_T){0};                         \
                                                                          \
        const SCALAR input_values[] =                                     \
        {                                                                 \
            dynamic_pressure_pa,                                          \
            reference_area_m2,                                            \
            reference_diameter_m,                                         \
            orientation.x,                                                \
            orientation.y,                                                \
            orientation.z,                                                \
            orientation.w,                                                \
            coefficients.force_x_coefficient,                             \
            coefficients.force_y_coefficient,                             \
            coefficients.force_z_coefficient,                             \
            coefficients.roll_moment_coefficient,                         \
            coefficients.pitch_moment_coefficient,                        \
            coefficients.yaw_moment_coefficient                           \
        };                                                                \
                                                                          \
        /* Global NaN precedence across the complete numeric input set. */ \
        for (size_t i = 0;                                                \
             i < sizeof(input_values) / sizeof(input_values[0]);          \
             ++i)                                                         \
        {                                                                 \
            if (isnan(input_values[i]))                                   \
                return BBTC_STATUS_NAN_INPUT;                             \
        }                                                                 \
                                                                          \
        /* Infinity is considered only after every input is known non-NaN. */\
        for (size_t i = 0;                                                \
             i < sizeof(input_values) / sizeof(input_values[0]);          \
             ++i)                                                         \
        {                                                                 \
            if (isinf(input_values[i]))                                   \
                return BBTC_STATUS_NONFINITE_INPUT;                       \
        }                                                                 \
                                                                          \
        if (dynamic_pressure_pa < (SCALAR)0)                              \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                            \
                                                                          \
        if (reference_area_m2 <= (SCALAR)0)                              \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                            \
                                                                          \
        if (reference_diameter_m <= (SCALAR)0)                           \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                            \
                                                                          \
        /*                                                                 \
         * Use the same common float-sized orientation acceptance floor as  \
         * B2 and EB3.1. The norm itself uses the existing overflow-aware     \
         * native quaternion norm helper.                                    \
         */                                                               \
        const SCALAR orientation_norm = QUAT_NORM_FN(orientation);        \
        const SCALAR orientation_norm_squared =                           \
            orientation_norm * orientation_norm;                          \
        const SCALAR orientation_tolerance =                              \
            (SCALAR)(64.0f * FLT_EPSILON);                               \
                                                                          \
        if (FABS_FN(orientation_norm_squared - (SCALAR)1)                \
            > orientation_tolerance)                                      \
        {                                                                 \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                            \
        }                                                                 \
                                                                          \
        /*                                                                 \
         * This fast path occurs only after every numeric/domain check above.\
         * It avoids irrelevant normalization and products when aerodynamic  \
         * loading is mathematically exactly zero.                          \
         */                                                               \
        if (dynamic_pressure_pa == (SCALAR)0)                             \
            return BBTC_STATUS_SUCCESS;                                   \
                                                                          \
        QUAT_T normalized_orientation = {0};                              \
                                                                          \
        if (QUAT_NORMALIZE_FN(&orientation, &normalized_orientation)      \
            != BBTC_STATUS_SUCCESS)                                       \
        {                                                                 \
            return BBTC_STATUS_NUMERICAL_FAILURE;                         \
        }                                                                 \
                                                                          \
        VEC_T force_body = {0};                                           \
        VEC_T moment_body = {0};                                          \
                                                                          \
        const SCALAR force_x_factors[] =                                  \
        {                                                                 \
            dynamic_pressure_pa,                                          \
            reference_area_m2,                                            \
            coefficients.force_x_coefficient                              \
        };                                                                \
        const SCALAR force_y_factors[] =                                  \
        {                                                                 \
            dynamic_pressure_pa,                                          \
            reference_area_m2,                                            \
            coefficients.force_y_coefficient                              \
        };                                                                \
        const SCALAR force_z_factors[] =                                  \
        {                                                                 \
            dynamic_pressure_pa,                                          \
            reference_area_m2,                                            \
            coefficients.force_z_coefficient                              \
        };                                                                \
                                                                          \
        const SCALAR moment_x_factors[] =                                 \
        {                                                                 \
            dynamic_pressure_pa,                                          \
            reference_area_m2,                                            \
            reference_diameter_m,                                         \
            coefficients.roll_moment_coefficient                          \
        };                                                                \
        const SCALAR moment_y_factors[] =                                 \
        {                                                                 \
            dynamic_pressure_pa,                                          \
            reference_area_m2,                                            \
            reference_diameter_m,                                         \
            coefficients.pitch_moment_coefficient                         \
        };                                                                \
        const SCALAR moment_z_factors[] =                                 \
        {                                                                 \
            dynamic_pressure_pa,                                          \
            reference_area_m2,                                            \
            reference_diameter_m,                                         \
            coefficients.yaw_moment_coefficient                           \
        };                                                                \
                                                                          \
        if (bbtc_eb_aerodynamic_load_product_##SUFFIX(                    \
                force_x_factors, 3, &force_body.x                         \
            ) != BBTC_STATUS_SUCCESS                                      \
            || bbtc_eb_aerodynamic_load_product_##SUFFIX(                \
                force_y_factors, 3, &force_body.y                         \
            ) != BBTC_STATUS_SUCCESS                                      \
            || bbtc_eb_aerodynamic_load_product_##SUFFIX(                \
                force_z_factors, 3, &force_body.z                         \
            ) != BBTC_STATUS_SUCCESS                                      \
            || bbtc_eb_aerodynamic_load_product_##SUFFIX(                \
                moment_x_factors, 4, &moment_body.x                       \
            ) != BBTC_STATUS_SUCCESS                                      \
            || bbtc_eb_aerodynamic_load_product_##SUFFIX(                \
                moment_y_factors, 4, &moment_body.y                       \
            ) != BBTC_STATUS_SUCCESS                                      \
            || bbtc_eb_aerodynamic_load_product_##SUFFIX(                \
                moment_z_factors, 4, &moment_body.z                       \
            ) != BBTC_STATUS_SUCCESS)                                     \
        {                                                                 \
            return BBTC_STATUS_NUMERICAL_FAILURE;                         \
        }                                                                 \
                                                                          \
        /*                                                                 \
         * Rotate body unit axes rather than the potentially enormous force  \
         * vector directly. This keeps the quaternion arithmetic bounded and \
         * leaves only finite basis*force contributions to sum.             \
         */                                                               \
        const VEC_T generated_x_basis = QUAT_ROTATE_FN(                   \
            normalized_orientation,                                       \
            ((VEC_T){ .x = (SCALAR)1 })                                  \
        );                                                                \
        const VEC_T generated_y_basis = QUAT_ROTATE_FN(                   \
            normalized_orientation,                                       \
            ((VEC_T){ .y = (SCALAR)1 })                                  \
        );                                                                \
        const VEC_T generated_z_basis = QUAT_ROTATE_FN(                   \
            normalized_orientation,                                       \
            ((VEC_T){ .z = (SCALAR)1 })                                  \
        );                                                                \
                                                                          \
        VEC_T x_basis = {0};                                              \
        VEC_T y_basis = {0};                                              \
        VEC_T z_basis = {0};                                              \
                                                                          \
        if (bbtc_eb_aerodynamic_basis_component_##SUFFIX(                 \
                generated_x_basis.x, &x_basis.x                           \
            ) != BBTC_STATUS_SUCCESS                                      \
            || bbtc_eb_aerodynamic_basis_component_##SUFFIX(             \
                generated_x_basis.y, &x_basis.y                           \
            ) != BBTC_STATUS_SUCCESS                                      \
            || bbtc_eb_aerodynamic_basis_component_##SUFFIX(             \
                generated_x_basis.z, &x_basis.z                           \
            ) != BBTC_STATUS_SUCCESS                                      \
            || bbtc_eb_aerodynamic_basis_component_##SUFFIX(             \
                generated_y_basis.x, &y_basis.x                           \
            ) != BBTC_STATUS_SUCCESS                                      \
            || bbtc_eb_aerodynamic_basis_component_##SUFFIX(             \
                generated_y_basis.y, &y_basis.y                           \
            ) != BBTC_STATUS_SUCCESS                                      \
            || bbtc_eb_aerodynamic_basis_component_##SUFFIX(             \
                generated_y_basis.z, &y_basis.z                           \
            ) != BBTC_STATUS_SUCCESS                                      \
            || bbtc_eb_aerodynamic_basis_component_##SUFFIX(             \
                generated_z_basis.x, &z_basis.x                           \
            ) != BBTC_STATUS_SUCCESS                                      \
            || bbtc_eb_aerodynamic_basis_component_##SUFFIX(             \
                generated_z_basis.y, &z_basis.y                           \
            ) != BBTC_STATUS_SUCCESS                                      \
            || bbtc_eb_aerodynamic_basis_component_##SUFFIX(             \
                generated_z_basis.z, &z_basis.z                           \
            ) != BBTC_STATUS_SUCCESS)                                     \
        {                                                                 \
            return BBTC_STATUS_NUMERICAL_FAILURE;                         \
        }                                                                 \
                                                                          \
        VEC_T force_reference = {0};                                      \
                                                                          \
        if (bbtc_eb_aerodynamic_sum3_##SUFFIX(                            \
                x_basis.x * force_body.x,                                 \
                y_basis.x * force_body.y,                                 \
                z_basis.x * force_body.z,                                 \
                &force_reference.x                                        \
            ) != BBTC_STATUS_SUCCESS                                      \
            || bbtc_eb_aerodynamic_sum3_##SUFFIX(                        \
                x_basis.y * force_body.x,                                 \
                y_basis.y * force_body.y,                                 \
                z_basis.y * force_body.z,                                 \
                &force_reference.y                                        \
            ) != BBTC_STATUS_SUCCESS                                      \
            || bbtc_eb_aerodynamic_sum3_##SUFFIX(                        \
                x_basis.z * force_body.x,                                 \
                y_basis.z * force_body.y,                                 \
                z_basis.z * force_body.z,                                 \
                &force_reference.z                                        \
            ) != BBTC_STATUS_SUCCESS)                                     \
        {                                                                 \
            return BBTC_STATUS_NUMERICAL_FAILURE;                         \
        }                                                                 \
                                                                          \
        FORCE_MOMENT_T result =                                           \
        {                                                                 \
            .applied_force_reference_n = force_reference,                 \
            .applied_moment_body_n_m = moment_body                        \
        };                                                                \
                                                                          \
        /* Public load zeros are canonical +0 regardless of input signs. */\
        if (result.applied_force_reference_n.x == (SCALAR)0)             \
            result.applied_force_reference_n.x = (SCALAR)0;              \
        if (result.applied_force_reference_n.y == (SCALAR)0)             \
            result.applied_force_reference_n.y = (SCALAR)0;              \
        if (result.applied_force_reference_n.z == (SCALAR)0)             \
            result.applied_force_reference_n.z = (SCALAR)0;              \
        if (result.applied_moment_body_n_m.x == (SCALAR)0)               \
            result.applied_moment_body_n_m.x = (SCALAR)0;                \
        if (result.applied_moment_body_n_m.y == (SCALAR)0)               \
            result.applied_moment_body_n_m.y = (SCALAR)0;                \
        if (result.applied_moment_body_n_m.z == (SCALAR)0)               \
            result.applied_moment_body_n_m.z = (SCALAR)0;                \
                                                                          \
        *out_force_moment = result;                                       \
        return BBTC_STATUS_SUCCESS;                                       \
    }


BBTC_EB_DEFINE_AERODYNAMIC_FORCE_MOMENT_EVALUATOR(
    float,
    float,
    bbtc_eb_vec3_float_t,
    bbtc_eb_quat_float_t,
    bbtc_eb_aerodynamic_coefficients_float_t,
    bbtc_eb_force_moment_float_t,
    fabsf,
    bbtc_eb_internal_quat_norm_float,
    bbtc_eb_internal_quat_normalize_float,
    bbtc_eb_internal_quat_rotate_vec3_float
)

BBTC_EB_DEFINE_AERODYNAMIC_FORCE_MOMENT_EVALUATOR(double,
                                                  double,
                                                  bbtc_eb_vec3_double_t,
                                                  bbtc_eb_quat_double_t,
                                                  bbtc_eb_aerodynamic_coefficients_double_t,
                                                  bbtc_eb_force_moment_double_t,
                                                  fabs,
                                                  bbtc_eb_internal_quat_norm_double,
                                                  bbtc_eb_internal_quat_normalize_double,
                                                  bbtc_eb_internal_quat_rotate_vec3_double
)

BBTC_EB_DEFINE_AERODYNAMIC_FORCE_MOMENT_EVALUATOR(long_double,
                                                  long double,
                                                  bbtc_eb_vec3_long_double_t,
                                                  bbtc_eb_quat_long_double_t,
                                                  bbtc_eb_aerodynamic_coefficients_long_double_t,
                                                  bbtc_eb_force_moment_long_double_t,
                                                  fabsl,
                                                  bbtc_eb_internal_quat_norm_long_double,
                                                  bbtc_eb_internal_quat_normalize_long_double,
                                                  bbtc_eb_internal_quat_rotate_vec3_long_double
)

#undef BBTC_EB_DEFINE_AERODYNAMIC_FORCE_MOMENT_EVALUATOR
#undef BBTC_EB_DEFINE_AERODYNAMIC_FORCE_MOMENT_HELPERS
