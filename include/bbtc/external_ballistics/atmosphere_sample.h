/**
 * @file
 * @brief Precision-qualified atmosphere-only sample values and validation.
 *
 * EB5.1 separates local thermodynamics from local air velocity. This record
 * reuses sealed B4 scalar validity rules without imposing a physical model.
 * All values remain in their declared native floating-point family.
 */
#ifndef BBTC_EXTERNAL_BALLISTICS_ATMOSPHERE_SAMPLE_H
#define BBTC_EXTERNAL_BALLISTICS_ATMOSPHERE_SAMPLE_H

#include <bbtc/status.h>

#ifdef __cplusplus
    extern "C" {
#endif

/**
 * @brief One already-evaluated local thermodynamic/acoustic state (float).
 *
 * This is a *value*, not a closure relation or model definition. No field
 * is inferred from another; a valid sample need not satisfy the ideal-gas
 * equation. Position, altitude, time, wind, humidity, and provenance are
 * intentionally absent. The caller supplies those through a provider or
 * a future concrete atmosphere-model interface.
 *
 * Canonical exact vacuum uses a positive temperature and zero pressure,
 * density, and sound speed. Other B4-permitted zero-density combinations
 * remain valid; this generic boundary must not strengthen sealed B4 rules.
 */
typedef struct bbtc_eb_atmosphere_sample_float_t
{
    /** Local absolute thermodynamic temperature in kelvin; must be > 0. */
    float temperature_k;

    /** Local absolute static pressure in pascals; must be >= 0. */
    float absolute_pressure_pa;

    /** Mass density of the local atmospheric medium, in kg/m^3; >= 0. */
    float air_density_kg_per_m3;

    /** Acoustic propagation speed in m/s; nonnegative, positive if dense. */
    float speed_of_sound_m_per_s;
}
bbtc_eb_atmosphere_sample_float_t;

/**
 * @brief Validate the complete native-float atmosphere sample.
 *
 * A null pointer returns INVALID_ARGUMENT. Otherwise NaN in *any* field
 * precedes infinity in *any* field; both precede physical-domain errors.
 * Temperature must be positive, other scalars nonnegative, and positive
 * density requires strictly positive sound speed. No equation of state,
 * standard atmosphere, vacuum repair, or numerical approximation is applied.
 *
 * @param sample Read-only sample; must not be null.
 * @return SUCCESS or INVALID_ARGUMENT, NAN_INPUT, NONFINITE_INPUT,
 *         OUTSIDE_DOMAIN, in the deterministic precedence stated above.
 */
bbtc_status_e
bbtc_eb_atmosphere_sample_validate_float(
    const bbtc_eb_atmosphere_sample_float_t* sample
);

/**
 * @brief One already-evaluated local thermodynamic/acoustic state (double).
 *
 * This is a *value*, not a closure relation or model definition. No field
 * is inferred from another; a valid sample need not satisfy the ideal-gas
 * equation. Position, altitude, time, wind, humidity, and provenance are
 * intentionally absent. The caller supplies those through a provider or
 * a future concrete atmosphere-model interface.
 *
 * Canonical exact vacuum uses a positive temperature and zero pressure,
 * density, and sound speed. Other B4-permitted zero-density combinations
 * remain valid; this generic boundary must not strengthen sealed B4 rules.
 */
typedef struct bbtc_eb_atmosphere_sample_double_t
{
    /** Local absolute thermodynamic temperature in kelvin; must be > 0. */
    double temperature_k;

    /** Local absolute static pressure in pascals; must be >= 0. */
    double absolute_pressure_pa;

    /** Mass density of the local atmospheric medium, in kg/m^3; >= 0. */
    double air_density_kg_per_m3;

    /** Acoustic propagation speed in m/s; nonnegative, positive if dense. */
    double speed_of_sound_m_per_s;
}
bbtc_eb_atmosphere_sample_double_t;

/**
 * @brief Validate the complete native-double atmosphere sample.
 *
 * A null pointer returns INVALID_ARGUMENT. Otherwise NaN in *any* field
 * precedes infinity in *any* field; both precede physical-domain errors.
 * Temperature must be positive, other scalars nonnegative, and positive
 * density requires strictly positive sound speed. No equation of state,
 * standard atmosphere, vacuum repair, or numerical approximation is applied.
 *
 * @param sample Read-only sample; must not be null.
 * @return SUCCESS or INVALID_ARGUMENT, NAN_INPUT, NONFINITE_INPUT,
 *         OUTSIDE_DOMAIN, in the deterministic precedence stated above.
 */
bbtc_status_e
bbtc_eb_atmosphere_sample_validate_double(
    const bbtc_eb_atmosphere_sample_double_t* sample
);

/**
 * @brief One already-evaluated local thermodynamic/acoustic state (long double).
 *
 * This is a *value*, not a closure relation or model definition. No field
 * is inferred from another; a valid sample need not satisfy the ideal-gas
 * equation. Position, altitude, time, wind, humidity, and provenance are
 * intentionally absent. The caller supplies those through a provider or
 * a future concrete atmosphere-model interface.
 *
 * Canonical exact vacuum uses a positive temperature and zero pressure,
 * density, and sound speed. Other B4-permitted zero-density combinations
 * remain valid; this generic boundary must not strengthen sealed B4 rules.
 */
typedef struct bbtc_eb_atmosphere_sample_long_double_t
{
    /** Local absolute thermodynamic temperature in kelvin; must be > 0. */
    long double temperature_k;

    /** Local absolute static pressure in pascals; must be >= 0. */
    long double absolute_pressure_pa;

    /** Mass density of the local atmospheric medium, in kg/m^3; >= 0. */
    long double air_density_kg_per_m3;

    /** Acoustic propagation speed in m/s; nonnegative, positive if dense. */
    long double speed_of_sound_m_per_s;
}
bbtc_eb_atmosphere_sample_long_double_t;

/**
 * @brief Validate the complete native-long-double atmosphere sample.
 *
 * A null pointer returns INVALID_ARGUMENT. Otherwise NaN in *any* field
 * precedes infinity in *any* field; both precede physical-domain errors.
 * Temperature must be positive, other scalars nonnegative, and positive
 * density requires strictly positive sound speed. No equation of state,
 * standard atmosphere, vacuum repair, or numerical approximation is applied.
 *
 * @param sample Read-only sample; must not be null.
 * @return SUCCESS or INVALID_ARGUMENT, NAN_INPUT, NONFINITE_INPUT,
 *         OUTSIDE_DOMAIN, in the deterministic precedence stated above.
 */
bbtc_status_e
bbtc_eb_atmosphere_sample_validate_long_double(
    const bbtc_eb_atmosphere_sample_long_double_t* sample
);


#ifdef __cplusplus
    }    /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_ATMOSPHERE_SAMPLE_H */
