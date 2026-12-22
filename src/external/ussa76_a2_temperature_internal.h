/**
 * @file
 * @brief Internal temperature-only kernel for USSA76 1976 upper atmosphere.
 *
 * @details This is an A2-P1 implementation interface, deliberately not a
 * released public header. It evaluates only the kinetic temperature T(Z) in
 * kelvins for geometric altitude Z in the closed interval [86, 1000] km.
 *
 * The U.S. Standard Atmosphere, 1976, NOAA-S/T 76-1562, section 1.2.5,
 * equations (25), (27), (29), and (31), defines four upper-temperature
 * regions. The species-resolved number-density model, mass density, partial
 * pressures, and any physically applicable acoustic quantity are NOT part of
 * this kernel. In particular, kinetic temperature alone cannot establish a
 * continuum sound speed or the applicability of continuum aerodynamics.
 *
 * Source: https://www.ngdc.noaa.gov/stp/space-weather/online-publications/
 *         miscellaneous/us-standard-atmosphere-1976/
 *         us-standard-atmosphere_st76-1562_noaa.pdf
 *
 * All three functions have identical status, ownership, and unit contracts.
 * They use their own native mathematical library functions (sqrt[f|l] and
 * exp[f|l]); none routes its input or intermediate operations through double.
 */
#ifndef BBTC_EXTERNAL_USSA76_A2_TEMPERATURE_INTERNAL_H
#define BBTC_EXTERNAL_USSA76_A2_TEMPERATURE_INTERNAL_H 1

#include <bbtc/status.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Evaluate the USSA76 reference kinetic temperature in native float.
 *
 * @param geometric_altitude_m Geometric altitude above the USSA76 reference
 *        mean-sea-level surface, in metres, inclusive [86'000, 1'000'000].
 *        This is NOT geopotential altitude or an arbitrary world-frame Y.
 * @param out_temperature_k Required, writable, nonaliasing output in kelvins.
 *        A nonnull destination is set to exact positive zero before validation
 *        and remains positive zero for every unsuccessful return.
 *
 * @return BBTC_STATUS_SUCCESS on a valid computed temperature;
 *         BBTC_STATUS_INVALID_ARGUMENT for null output;
 *         BBTC_STATUS_NAN_INPUT for NaN input;
 *         BBTC_STATUS_NONFINITE_INPUT for either infinity;
 *         BBTC_STATUS_OUTSIDE_DOMAIN for finite out-of-range altitude;
 *         BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION for unsupported initial
 *         platform/ABI/rounding mode; otherwise BBTC_STATUS_NUMERICAL_FAILURE.
 *
 * @pre FE_TONEAREST is required in the calling thread for the whole call.
 * @note The initial experimental build profile matches A1: Linux x86-64,
 *       IEEE-binary float and double, and x87 extended long double. There is
 *       no heap allocation, mutable global model state, or initialization.
 *       Calls are reentrant, but can set normal floating-point status flags.
 *       They do not clear or restore exception flags.
 * @warning This is the fixed 1976 reference profile for specified mean solar
 *          conditions, not a forecast or measured thermospheric temperature.
 */
bbtc_status_e bbtc_eb_ussa76_a2_temperature_float(
    float geometric_altitude_m,
    float* out_temperature_k
);

/** @brief Native-double counterpart with the same semantics as float. */
bbtc_status_e bbtc_eb_ussa76_a2_temperature_double(
    double geometric_altitude_m,
    double* out_temperature_k
);

/** @brief Native-long-double counterpart with the same semantics as float. */
bbtc_status_e bbtc_eb_ussa76_a2_temperature_long_double(
    long double geometric_altitude_m,
    long double* out_temperature_k
);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_USSA76_A2_TEMPERATURE_INTERNAL_H */
