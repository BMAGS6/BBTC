/**
 * @file
 * @brief Experimental, standalone C23 USSA76 lower-atmosphere evaluator.
 *
 * @details
 * This file belongs to the unaccepted EB5.2 A1.3 numerical investigation.
 * It is NOT a public BBTC header and must not be installed into BBTC's API.
 * Every public prototype in this experimental package has an explicit native
 * precision suffix and takes a geometric altitude relative to the 1976
 * reference sea-level surface. No network, heap, callbacks, or global mutable
 * state are involved.
 *
 * Scientific basis: NASA-TM-X-74335 / NOAA-S/T-76-1562, U.S. Standard
 * Atmosphere 1976, lower-region equations and Tables 2, 4 and 8.
 * The 80–86 km molecular-mass interpolation is a BBTC *proposed* convention,
 * not a claim that the source mandates this interpolation scheme.
 */
#ifndef A13_EXPERIMENTAL_EVALUATOR_H
#define A13_EXPERIMENTAL_EVALUATOR_H 1

/**
 * @brief Local experiment status, numerically aligned with selected BBTC statuses.
 *
 * @warning This experimental enum is not an exported or frozen BBTC ABI.
 */
typedef enum a13_status
{
    A13_STATUS_SUCCESS           = 0,
    A13_STATUS_INVALID_ARGUMENT  = 1,
    A13_STATUS_NONFINITE_INPUT   = 2,
    A13_STATUS_OUTSIDE_DOMAIN    = 3,
    A13_STATUS_NUMERICAL_FAILURE = 7,
    A13_STATUS_NAN_INPUT         = 10
}
a13_status_e;

/**
 * @brief A calculated lower-atmosphere state in native float precision.
 *
 * The speed is a *formal* continuum-acoustic coefficient; its evaluation at
 * high altitude is not a declaration of valid continuum acoustics or drag.
 */
typedef struct a13_sample_float_t
{
    float temperature_k;          /**< Kinetic thermodynamic temperature, K. */
    float absolute_pressure_pa;   /**< Absolute static pressure, Pa. */
    float air_density_kg_per_m3;  /**< Dry neutral mass density, kg/m^3. */
    float speed_of_sound_m_per_s; /**< Formal sound-speed coefficient, m/s. */
}
a13_sample_float_t;

/** @brief A calculated lower-atmosphere state in native double precision. */
typedef struct a13_sample_double_t
{
    double temperature_k;          /**< Kinetic thermodynamic temperature, K. */
    double absolute_pressure_pa;   /**< Absolute static pressure, Pa. */
    double air_density_kg_per_m3;  /**< Dry neutral mass density, kg/m^3. */
    double speed_of_sound_m_per_s; /**< Formal sound-speed coefficient, m/s. */
}
a13_sample_double_t;

/** @brief A calculated lower-atmosphere state in native long-double precision. */
typedef struct a13_sample_long_double_t
{
    long double temperature_k;          /**< Kinetic thermodynamic temperature, K. */
    long double absolute_pressure_pa;   /**< Absolute static pressure, Pa. */
    long double air_density_kg_per_m3;  /**< Dry neutral mass density, kg/m^3. */
    long double speed_of_sound_m_per_s; /**< Formal sound-speed coefficient, m/s. */
}
a13_sample_long_double_t;

/**
 * @brief Evaluate the dry USSA76 lower atmosphere using float arithmetic.
 *
 * @param geometric_altitude_m Geometric altitude, metres; inclusive [0, 86000].
 * @param out_sample Required, non-overlapping output; exactly zero on failure.
 * @return SUCCESS for a finite positive sample; otherwise INVALID_ARGUMENT,
 *         NAN_INPUT, NONFINITE_INPUT, OUTSIDE_DOMAIN, or NUMERICAL_FAILURE.
 *
 * @note Input NaN precedes infinity, which precedes domain failure.
 * @note No clamping, hidden unit conversion, weather lookup, or allocation.
 */
a13_status_e
a13_evaluate_float(float geometric_altitude_m, a13_sample_float_t* out_sample);

/**
 * @brief Evaluate the dry USSA76 lower atmosphere using double arithmetic.
 *
 * @param geometric_altitude_m Geometric altitude, metres; inclusive [0, 86000].
 * @param out_sample Required, non-overlapping output; exactly zero on failure.
 * @return SUCCESS or one of the documented a13_status_e failure values.
 * @note The sample's temperature is kinetic while density and formal sound
 *       speed use molecular-scale temperature in the defining USSA76 equations.
 */
a13_status_e
a13_evaluate_double(double geometric_altitude_m, a13_sample_double_t* out_sample);

/**
 * @brief Evaluate the dry USSA76 lower atmosphere using long-double arithmetic.
 *
 * @param geometric_altitude_m Geometric altitude, metres; inclusive [0, 86000].
 * @param out_sample Required, non-overlapping output; exactly zero on failure.
 * @return SUCCESS or one of the documented a13_status_e failure values.
 * @note The long-double code uses long-double literals and
 *       expl/log1pl/sqrtl; no intermediate calculation intentionally
 *       passes through double.
 */
a13_status_e
a13_evaluate_long_double(
    long double geometric_altitude_m,
    a13_sample_long_double_t* out_sample
);

#endif /* A13_EXPERIMENTAL_EVALUATOR_H */
