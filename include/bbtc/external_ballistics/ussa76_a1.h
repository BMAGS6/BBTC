/**
 * @file
 * @brief Dry USSA76 1976 lower-atmosphere direct geometric-altitude model.
 *
 * @details EB5.2 A1-N5 production implementation candidate. The A1 scientific
 * model and native-input boundary ownership follow approved D01-D09/N5-01.
 * This API is included in the BBTC library only when the experimental build
 * option BBTC_ENABLE_USSA76_A1 is enabled. It is not a released API contract.
 * No host world coordinate, wind, time, humidity, A2 dispatch or heap exists.
 */
#ifndef BBTC_EXTERNAL_BALLISTICS_USSA76_A1_H
#define BBTC_EXTERNAL_BALLISTICS_USSA76_A1_H

#include <bbtc/external_ballistics/atmosphere_sample.h>
#include <bbtc/status.h>

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Six checked geometric cutoffs for the native-float A1 evaluator. */
typedef struct bbtc_eb_ussa76_a1_float_t
{
    float layer_cutoff_geometric_m[6];
    uint32_t ready;
} bbtc_eb_ussa76_a1_float_t;

/** @brief Six checked geometric cutoffs for the native-double A1 evaluator. */
typedef struct bbtc_eb_ussa76_a1_double_t
{
    double layer_cutoff_geometric_m[6];
    uint32_t ready;
} bbtc_eb_ussa76_a1_double_t;

/** @brief Six checked geometric cutoffs for native x87 long-double A1. */
typedef struct bbtc_eb_ussa76_a1_long_double_t
{
    long double layer_cutoff_geometric_m[6];
    uint32_t ready;
} bbtc_eb_ussa76_a1_long_double_t;

/**
 * @brief Initialize a caller-owned native-float A1 context transactionally.
 * @param out_context Required writable storage; immediately cleared if nonnull.
 * @return SUCCESS; INVALID_ARGUMENT for null; UNSUPPORTED_MODEL_OR_OPTION for
 *         unsupported ABI, rounding mode or failed exact-threshold verification.
 * @note A successful context is immutable. Borrowed readers may share it only
 *       after synchronized publication and while its owner keeps it alive.
 */
bbtc_status_e bbtc_eb_ussa76_a1_init_float(bbtc_eb_ussa76_a1_float_t* out_context);

/** @brief Native-double equivalent of bbtc_eb_ussa76_a1_init_float(). */
bbtc_status_e bbtc_eb_ussa76_a1_init_double(bbtc_eb_ussa76_a1_double_t* out_context);

/** @brief Native-long-double equivalent of bbtc_eb_ussa76_a1_init_float(). */
bbtc_status_e bbtc_eb_ussa76_a1_init_long_double(
    bbtc_eb_ussa76_a1_long_double_t* out_context
);

/**
 * @brief Sample direct dry A1 at an already-represented geometric altitude.
 * @param context Required initialized, immutable native-float A1 context.
 * @param geometric_altitude_m Finite metres, inclusive [0, 86000]; -0 valid.
 * @param out_sample Required, nonaliasing destination; exact +0 fields on error.
 * @return INVALID_ARGUMENT for bad context/output; NAN_INPUT, NONFINITE_INPUT,
 *         OUTSIDE_DOMAIN in that order; UNSUPPORTED_MODEL_OR_OPTION for wrong
 *         floating environment; NUMERICAL_FAILURE for bad computed result;
 *         otherwise SUCCESS.
 * @warning The reported speed is a FORMAL acoustic coefficient even near
 *          86 km; it does not establish physical continuum-flow validity.
 * @note The owner must not mutate the context or the current thread's rounding
 *       mode during a call. Evaluation itself allocates nothing and is reentrant.
 */
bbtc_status_e bbtc_eb_ussa76_a1_evaluate_float(
    const bbtc_eb_ussa76_a1_float_t* context,
    float geometric_altitude_m,
    bbtc_eb_atmosphere_sample_float_t* out_sample
);

/** @brief Native-double equivalent of bbtc_eb_ussa76_a1_evaluate_float(). */
bbtc_status_e bbtc_eb_ussa76_a1_evaluate_double(
    const bbtc_eb_ussa76_a1_double_t* context,
    double geometric_altitude_m,
    bbtc_eb_atmosphere_sample_double_t* out_sample
);

/** @brief Native-long-double equivalent of bbtc_eb_ussa76_a1_evaluate_float(). */
bbtc_status_e bbtc_eb_ussa76_a1_evaluate_long_double(
    const bbtc_eb_ussa76_a1_long_double_t* context,
    long double geometric_altitude_m,
    bbtc_eb_atmosphere_sample_long_double_t* out_sample
);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_USSA76_A1_H */
