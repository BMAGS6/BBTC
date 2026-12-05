/**
 * @file
 * @brief EB3.5 adapter from the sealed EB3.3 basic aerodynamic model.
 *
 * This source intentionally contains almost no aerodynamic mathematics.
 * Reimplementing the EB3.3 equations here would create a second source of
 * truth and risk semantic drift between direct EB3.3 evaluation and EB3.5
 * provider-based composition.
 *
 * Instead, each private adapter callback:
 *
 * 1. treats the borrowed provider context as the matching EB3.3 model;
 * 2. invokes the sealed EB3.3 evaluator directly;
 * 3. propagates any EB3.3 failure unchanged;
 * 4. copies the already-validated six coefficients without reinterpretation;
 * 5. copies the applicability mask without normalization; and
 * 6. commits the complete generic provider result once.
 *
 * The public binding functions separately validate the model before exposing
 * a provider descriptor. This means an ordinary caller cannot obtain a BBTC
 * basic-model provider backed by an invalid model.
 */

#include <bbtc/external_ballistics/basic_aerodynamic_model_provider.h>

#include <stddef.h>


/**
 * @brief Define one complete native-scalar EB3.3-to-EB3.5 adapter family.
 *
 * MODEL_VALIDATE and MODEL_EVALUATE are explicit macro parameters so each
 * generated family remains visibly tied to its native sealed EB3.3 entry
 * points. No scalar family is routed through another.
 *
 * The callback uses a local EB3.3 result. Even though the outer generic
 * dispatcher already provides transactional isolation, keeping the adapter
 * itself fail-closed avoids leaking partially translated output if the callback
 * is invoked through its public provider function pointer.
 */
#define BBTC_EB_DEFINE_BASIC_AERODYNAMIC_MODEL_PROVIDER(                      \
    SUFFIX, SCALAR, MODEL_T, ANGLES_T, BASIC_RESULT_T,                        \
    GENERIC_RESULT_T, PROVIDER_T, MODEL_VALIDATE, MODEL_EVALUATE              \
)                                                                              \
    static bbtc_status_e                                                       \
    bbtc_eb_basic_aerodynamic_model_provider_callback_##SUFFIX(               \
        const void* const context,                                             \
        const SCALAR mach_number,                                              \
        const ANGLES_T* const aerodynamic_angles,                              \
        GENERIC_RESULT_T* const out_result                                     \
    )                                                                          \
    {                                                                          \
        if (out_result == NULL)                                                \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        *out_result = (GENERIC_RESULT_T){0};                                   \
                                                                               \
        if (context == NULL || aerodynamic_angles == NULL)                    \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        const MODEL_T* const model = context;                                  \
        BASIC_RESULT_T basic_result = {0};                                     \
                                                                               \
        const bbtc_status_e status = MODEL_EVALUATE(                           \
            mach_number,                                                       \
            aerodynamic_angles,                                                \
            model,                                                             \
            &basic_result                                                      \
        );                                                                     \
                                                                               \
        if (status != BBTC_STATUS_SUCCESS)                                     \
            return status;                                                     \
                                                                               \
        /*                                                                     \
         * The coefficient record type is exactly the same reusable public    \
         * EB3.3 coefficient type embedded by the generic provider result.     \
         * No sign conversion, clamping, scaling, or coordinate transform is  \
         * appropriate at this adapter boundary.                               \
         */                                                                    \
        const GENERIC_RESULT_T result =                                        \
        {                                                                      \
            .coefficients = basic_result.coefficients,                         \
            .applicability_flags = basic_result.applicability_flags            \
        };                                                                     \
                                                                               \
        *out_result = result;                                                  \
        return BBTC_STATUS_SUCCESS;                                            \
    }                                                                          \
                                                                               \
                                                                               \
    bbtc_status_e                                                              \
    bbtc_eb_basic_aerodynamic_model_provider_bind_##SUFFIX(                   \
        const MODEL_T* const model,                                            \
        PROVIDER_T* const out_provider                                         \
    )                                                                          \
    {                                                                          \
        if (out_provider == NULL)                                              \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        /*                                                                     \
         * Establish the exact fail-closed descriptor before inspecting the   \
         * model. This guarantees that no stale callback or context survives   \
         * a null or invalid-model binding attempt.                             \
         */                                                                    \
        *out_provider = (PROVIDER_T){0};                                       \
                                                                               \
        if (model == NULL)                                                     \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        const bbtc_status_e status = MODEL_VALIDATE(model);                    \
                                                                               \
        if (status != BBTC_STATUS_SUCCESS)                                     \
            return status;                                                     \
                                                                               \
        const PROVIDER_T provider =                                            \
        {                                                                      \
            .evaluate =                                                        \
                bbtc_eb_basic_aerodynamic_model_provider_callback_##SUFFIX,    \
            .context = model                                                   \
        };                                                                     \
                                                                               \
        *out_provider = provider;                                              \
        return BBTC_STATUS_SUCCESS;                                            \
    }


BBTC_EB_DEFINE_BASIC_AERODYNAMIC_MODEL_PROVIDER(
    float,
    float,
    bbtc_eb_basic_aerodynamic_model_float_t,
    bbtc_eb_aerodynamic_angles_float_t,
    bbtc_eb_basic_aerodynamic_result_float_t,
    bbtc_eb_aerodynamic_coefficient_result_float_t,
    bbtc_eb_aerodynamic_coefficient_provider_float_t,
    bbtc_eb_basic_aerodynamic_model_validate_float,
    bbtc_eb_basic_aerodynamic_model_evaluate_float
)

BBTC_EB_DEFINE_BASIC_AERODYNAMIC_MODEL_PROVIDER(
    double,
    double,
    bbtc_eb_basic_aerodynamic_model_double_t,
    bbtc_eb_aerodynamic_angles_double_t,
    bbtc_eb_basic_aerodynamic_result_double_t,
    bbtc_eb_aerodynamic_coefficient_result_double_t,
    bbtc_eb_aerodynamic_coefficient_provider_double_t,
    bbtc_eb_basic_aerodynamic_model_validate_double,
    bbtc_eb_basic_aerodynamic_model_evaluate_double
)

BBTC_EB_DEFINE_BASIC_AERODYNAMIC_MODEL_PROVIDER(
    long_double,
    long double,
    bbtc_eb_basic_aerodynamic_model_long_double_t,
    bbtc_eb_aerodynamic_angles_long_double_t,
    bbtc_eb_basic_aerodynamic_result_long_double_t,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t,
    bbtc_eb_aerodynamic_coefficient_provider_long_double_t,
    bbtc_eb_basic_aerodynamic_model_validate_long_double,
    bbtc_eb_basic_aerodynamic_model_evaluate_long_double
)

#undef BBTC_EB_DEFINE_BASIC_AERODYNAMIC_MODEL_PROVIDER
