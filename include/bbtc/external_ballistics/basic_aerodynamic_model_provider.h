/**
 * @file
 * @brief EB3.5 provider adapter for the sealed EB3.3 basic aerodynamic model.
 *
 * This facility binds an existing EB3.3 basic aerodynamic model into the
 * generic EB3.5 aerodynamic-coefficient provider abstraction.
 *
 * The adapter deliberately introduces no new aerodynamic law. Mach number,
 * angle interpretation, coefficient generation, calibration applicability,
 * diagnostic precedence, and native-precision behavior remain owned by the
 * sealed EB3.3 evaluator.
 *
 * Binding stores no model copy and performs no allocation. The returned
 * provider borrows the exact model pointer supplied by the caller, so that
 * model must remain alive and semantically immutable for as long as the
 * provider may be evaluated.
 */

#ifndef BBTC_EXTERNAL_BALLISTICS_BASIC_AERODYNAMIC_MODEL_PROVIDER_H
#define BBTC_EXTERNAL_BALLISTICS_BASIC_AERODYNAMIC_MODEL_PROVIDER_H

#include <bbtc/external_ballistics/aerodynamic_coefficient_provider.h>
#include <bbtc/external_ballistics/basic_aerodynamic_model.h>
#include <bbtc/status.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Bind a native-float EB3.3 model as an EB3.5 coefficient provider.
 *
 * @details
 * The model is validated before the provider becomes usable.
 *
 * When `out_provider` is non-null, every failure leaves it as an all-null
 * descriptor. On success:
 *
 * - `evaluate` refers to BBTC's native-float EB3.3 adapter callback; and
 * - `context` is exactly `model`.
 *
 * BBTC does not own, copy, mutate, or free the model.
 */
bbtc_status_e
bbtc_eb_basic_aerodynamic_model_provider_bind_float(
    const bbtc_eb_basic_aerodynamic_model_float_t* model,
    bbtc_eb_aerodynamic_coefficient_provider_float_t* out_provider
);


/** @brief Native-double equivalent of the EB3.3 provider binding. */
bbtc_status_e
bbtc_eb_basic_aerodynamic_model_provider_bind_double(
    const bbtc_eb_basic_aerodynamic_model_double_t* model,
    bbtc_eb_aerodynamic_coefficient_provider_double_t* out_provider
);


/** @brief Native-long-double equivalent of the EB3.3 provider binding. */
bbtc_status_e
bbtc_eb_basic_aerodynamic_model_provider_bind_long_double(
    const bbtc_eb_basic_aerodynamic_model_long_double_t* model,
    bbtc_eb_aerodynamic_coefficient_provider_long_double_t* out_provider
);

#ifdef __cplusplus
}   /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_BASIC_AERODYNAMIC_MODEL_PROVIDER_H */
