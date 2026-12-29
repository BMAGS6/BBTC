/**
 * @file reference_drag_provider.h
 * @brief Drag-1b4: reference-drag aerodynamic coefficient provider.
 *
 * This module connects the Drag-1b3c built-in Cd(Mach) datasets to the
 * generic EB3.5 aerodynamic coefficient-provider boundary. It introduces
 * no new interpolation, no new physics, and no new atmospheric or
 * kinematic code. Each callback delegates the Cd(Mach) lookup to
 * ::bbtc_eb_reference_drag_builtin_evaluate_<family> and applies the
 * caller's dimensionless form factor.
 *
 * @par Physical scope: axial drag at zero yaw
 *
 * The G1, G2, G5, G6, G7, G8, GI, GS, and RA4 reference curves tabulate a
 * single quantity: the zero-yaw axial drag coefficient as a function of
 * Mach number. They do NOT carry transverse-force, normal-force, or
 * moment information. Consequently, the coefficient result produced by
 * this provider is exactly:
 *
 *     C_X = -form_factor * Cd_reference(Mach)
 *     C_Y = 0
 *     C_Z = 0
 *     C_l = 0
 *     C_m = 0
 *     C_n = 0
 *
 * The negative sign on C_X follows the frozen body-axis convention
 * (body +X is forward): an axial drag force opposes forward motion.
 *
 * This is an AXIAL-ONLY, ZERO-YAW drag model. It is the physics that the
 * reference data actually justifies, no more. A caller who wants a
 * six-degree-of-freedom aerodynamic model with transverse forces and
 * moments needs a higher-fidelity model, which is a separate milestone.
 *
 * @par Applicability flags
 *
 * The generic provider callback receives the current aerodynamic angles
 * (angle of attack and sideslip). The provider uses them to report
 * applicability honestly:
 *
 *   - If both angles are exactly zero, the zero-yaw model is being used
 *     in exactly the regime it was defined for. The returned result
 *     carries `BBTC_APPLICABILITY_NONE_REPORTED`.
 *
 *   - If either angle is nonzero, the state has left the zero-yaw
 *     regime. The axial drag is now approximate (to second order in the
 *     angles for a symmetric body), and the five transverse/moment
 *     coefficients are being reported as zero even though a real body
 *     would have nonzero values. The returned result carries
 *     `BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED`.
 *
 * There is NO alpha/beta threshold. The condition is binary: zero angle
 * means exact, nonzero angle means approximate. This is deliberate:
 * the reference data does not justify picking a specific threshold, and
 * the project's discipline is to avoid inventing numerical thresholds
 * not backed by physical or empirical evidence.
 *
 * Note that in real flight, gravity drops the velocity vector relative
 * to the body almost immediately after launch, so alpha becomes nonzero
 * at once. The flag will therefore fire for essentially the entire
 * trajectory. That is correct: the zero-yaw model IS approximate for
 * essentially the entire trajectory.
 *
 * @par Form-factor convention
 *
 * The provider config carries a dimensionless form factor `i`, with
 *
 *     Cd_actual(Mach) = i * Cd_reference(Mach).
 *
 * This is the only coefficient convention the reference data supports.
 * Ballistic coefficient BC is related to form factor by
 *
 *     BC = SD / i       =>       i = SD / BC
 *
 * where SD is sectional density in the matching units. The helper
 * ::bbtc_eb_reference_drag_form_factor_<family> computes `i` from SI
 * sectional density and SI ballistic coefficient. The BC supplied to
 * that helper MUST be relative to the same reference model the provider
 * will use. No cross-model conversion is performed. Traditional
 * lb/in^2 BCs must be converted to kg/m^2 before the helper is called.
 *
 * @par Precision handling
 *
 * Each precision family (float, double, long double) has its own config
 * struct, its own bind function, its own callback, and its own
 * applicability/domain validation. No precision is derived from another
 * by casting. In particular, long double arithmetic stays in long double
 * throughout the callback.
 *
 * @par Lifetime, ownership, and thread safety
 *
 * Binding stores a borrowed pointer to the caller's config in the
 * provider's `context` field, matching the pattern used by
 * `basic_aerodynamic_model_provider`. The config must therefore outlive
 * the provider. The provider itself is a value record and may be copied
 * freely. Callbacks are reentrant while the borrowed config remains
 * unmodified. There is no allocation, no I/O, and no mutable global.
 */
#ifndef BBTC_EXTERNAL_BALLISTICS_REFERENCE_DRAG_PROVIDER_H
#define BBTC_EXTERNAL_BALLISTICS_REFERENCE_DRAG_PROVIDER_H 1

#include <bbtc/external_ballistics/aerodynamic_coefficient_provider.h>
#include <bbtc/external_ballistics/reference_drag_catalog.h>

#ifdef __cplusplus
    extern "C" {
#endif

/**
 * @brief Native-float reference-drag provider configuration.
 *
 * @details
 * `model` selects one of the Drag-1b3c built-in Cd(Mach) datasets. It
 * must be `built_in_available` and `QUALIFIED`. GL is rejected here for
 * the same reason it is rejected by the built-in API: it is a historical
 * G-function, not a Cd(Mach) curve.
 *
 * `form_factor` is the dimensionless multiplier `i` in
 * `Cd_actual = i * Cd_ref`. It must be finite and strictly positive.
 * See the file documentation for the relationship with BC.
 *
 * This is a value record. It is borrowed by the provider, not owned.
 */
typedef struct bbtc_eb_reference_drag_provider_config_float_t
{
    /** Built-in Cd/Mach model identity; must be available and qualified. */
    bbtc_eb_reference_drag_model_e model;

    /** Dimensionless form factor; finite and strictly positive. */
    float form_factor;
}
bbtc_eb_reference_drag_provider_config_float_t;

/** @brief Native-double counterpart of the provider configuration. */
typedef struct bbtc_eb_reference_drag_provider_config_double_t
{
    bbtc_eb_reference_drag_model_e model;
    double form_factor;
}
bbtc_eb_reference_drag_provider_config_double_t;

/** @brief Native-long-double counterpart of the provider configuration. */
typedef struct bbtc_eb_reference_drag_provider_config_long_double_t
{
    bbtc_eb_reference_drag_model_e model;
    long double form_factor;
}
bbtc_eb_reference_drag_provider_config_long_double_t;

/**
 * @brief Validate a native-float provider configuration without invoking it.
 *
 * @details
 * Validation order:
 * 1. Null config: INVALID_ARGUMENT.
 * 2. Catalog lookup failure (unknown model enum): the catalog status
 *    (typically UNSUPPORTED_MODEL_OR_OPTION).
 * 3. Model not built-in available (GL): UNSUPPORTED_MODEL_OR_OPTION.
 * 4. Model not qualified: UNSUPPORTED_MODEL_OR_OPTION.
 * 5. Form factor is NaN: NAN_INPUT.
 * 6. Form factor is infinite: NONFINITE_INPUT.
 * 7. Form factor <= 0: OUTSIDE_DOMAIN.
 *
 * Validation does not call any built-in evaluator and does not perform
 * numeric work beyond classifying the form factor. It is cheap.
 *
 * @param config Configuration record to validate.
 * @return BBTC_STATUS_SUCCESS if the config is usable.
 */
bbtc_status_e
bbtc_eb_reference_drag_provider_config_validate_float(
    const bbtc_eb_reference_drag_provider_config_float_t* config);

/** @brief Native-double configuration validation with identical ordering. */
bbtc_status_e
bbtc_eb_reference_drag_provider_config_validate_double(
    const bbtc_eb_reference_drag_provider_config_double_t* config);

/** @brief Native-long-double configuration validation. */
bbtc_status_e
bbtc_eb_reference_drag_provider_config_validate_long_double(
    const bbtc_eb_reference_drag_provider_config_long_double_t* config);

/**
 * @brief Bind a native-float reference-drag provider to the generic EB3.5
 *        coefficient-provider boundary.
 *
 * @details
 * On success, `*out_provider` becomes a valid
 * `bbtc_eb_aerodynamic_coefficient_provider_float_t` whose `evaluate`
 * callback is a private reference-drag callback and whose `context` is a
 * borrowed pointer to `config`. The callback:
 *
 *   1. validates its own arguments;
 *   2. delegates the Cd(Mach) lookup to
 *      ::bbtc_eb_reference_drag_builtin_evaluate_float;
 *   3. multiplies the returned Cd by the config's form factor;
 *   4. sets `force_x_coefficient = -Cd_actual`, and the other five
 *      coefficients to exact zero;
 *   5. sets applicability to NONE_REPORTED if both angles are zero, or
 *      REQUESTED_EFFECT_APPROXIMATED if either is nonzero; and
 *   6. commits the complete result once.
 *
 * Binding is fail-closed. On any error with nonnull `out_provider`, the
 * provider is left with `evaluate == NULL` and `context == NULL`.
 *
 * @param config Caller-owned configuration; must outlive the provider.
 * @param[out] out_provider Required destination for the bound provider.
 * @retval BBTC_STATUS_SUCCESS Provider bound.
 * @retval BBTC_STATUS_INVALID_ARGUMENT Null argument.
 * @retval BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION Model not available
 *         or not qualified.
 * @retval BBTC_STATUS_NAN_INPUT Form factor is NaN.
 * @retval BBTC_STATUS_NONFINITE_INPUT Form factor is infinite.
 * @retval BBTC_STATUS_OUTSIDE_DOMAIN Form factor is not strictly
 *         positive.
 */
bbtc_status_e
bbtc_eb_reference_drag_provider_bind_float(
    const bbtc_eb_reference_drag_provider_config_float_t* config,
    bbtc_eb_aerodynamic_coefficient_provider_float_t* out_provider);

/** @brief Native-double bind with identical contract. */
bbtc_status_e
bbtc_eb_reference_drag_provider_bind_double(
    const bbtc_eb_reference_drag_provider_config_double_t* config,
    bbtc_eb_aerodynamic_coefficient_provider_double_t* out_provider);

/** @brief Native-long-double bind with identical contract. */
bbtc_status_e
bbtc_eb_reference_drag_provider_bind_long_double(
    const bbtc_eb_reference_drag_provider_config_long_double_t* config,
    bbtc_eb_aerodynamic_coefficient_provider_long_double_t* out_provider);

/**
 * @brief Compute dimensionless form factor from SI sectional density and
 *        SI ballistic coefficient.
 *
 * @details
 * The physics is `i = SD / BC`. Inputs must be finite and strictly
 * positive. The result is checked for finiteness and positivity after
 * division.
 *
 * IMPORTANT: the caller MUST ensure `ballistic_coefficient_kg_per_m2`
 * is relative to the SAME reference model the provider will use. BC is
 * model-relative. Converting a G1 BC to a G7 BC requires the reference
 * curves themselves and a Mach-dependent conversion point; it is NOT a
 * simple ratio and is NOT performed here. Traditional lb/in^2 BCs must
 * be converted to kg/m^2 first (multiply by 703.069579639...). Sectional
 * density is `mass_kg / diameter_m^2`.
 *
 * Transactional output: `*out_form_factor` is set to positive zero
 * before validation and remains zero on error.
 *
 * @param sectional_density_kg_per_m2 Projectile mass divided by the
 *        squared reference diameter, in kg/m^2.
 * @param ballistic_coefficient_kg_per_m2 Ballistic coefficient relative
 *        to the same reference model the provider will use, in kg/m^2.
 * @param[out] out_form_factor Required dimensionless form factor.
 * @retval BBTC_STATUS_SUCCESS Valid form factor computed.
 * @retval BBTC_STATUS_INVALID_ARGUMENT Null output.
 * @retval BBTC_STATUS_NAN_INPUT Either input is NaN.
 * @retval BBTC_STATUS_NONFINITE_INPUT Either input is infinite.
 * @retval BBTC_STATUS_OUTSIDE_DOMAIN Either input is not strictly
 *         positive.
 * @retval BBTC_STATUS_NUMERICAL_FAILURE Ratio is not a finite positive
 *         value.
 */
bbtc_status_e
bbtc_eb_reference_drag_form_factor_float(
    float sectional_density_kg_per_m2,
    float ballistic_coefficient_kg_per_m2,
    float* out_form_factor);

/** @brief Native-double form-factor helper. */
bbtc_status_e
bbtc_eb_reference_drag_form_factor_double(
    double sectional_density_kg_per_m2,
    double ballistic_coefficient_kg_per_m2,
    double* out_form_factor);

/** @brief Native-long-double form-factor helper. */
bbtc_status_e
bbtc_eb_reference_drag_form_factor_long_double(
    long double sectional_density_kg_per_m2,
    long double ballistic_coefficient_kg_per_m2,
    long double* out_form_factor);

#ifdef __cplusplus
    } /* extern "C" */
#endif
#endif /* BBTC_EXTERNAL_BALLISTICS_REFERENCE_DRAG_PROVIDER_H */
