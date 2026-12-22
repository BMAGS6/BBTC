/**
 * @file
 * @brief Opt-in local-world-coordinate adapter for the complete USSA76 model.
 *
 * @details EB5.2 A2-P4b candidate. This is a spatial ADAPTER, not an
 * atmospheric equation, geodetic conversion, or EB5.1 atmosphere callback.
 * For a caller-defined Cartesian frame whose positions are in metres, the
 * GEOMETRIC altitude is obtained by projection onto a supplied unit-up vector:
 *
 * @f[
 *     Z(\mathbf p) = Z_0 + (\mathbf p-\mathbf p_0)\cdot\hat{\mathbf u}.
 * @f]
 *
 * Here Z0 is the reference geometric altitude in metres, p0 is its world
 * position in metres, and u is an already-normalized, dimensionless up
 * direction. This is a LOCAL PLANE-PARALLEL approximation: no Earth's radius,
 * geoid, terrain, latitude, ellipsoid, curvature, or game-world axis is
 * inferred. Neither the reference altitude nor the origin world coordinates
 * must themselves lie in the USSA76 domain; only the mapped query altitude
 * must lie in [0, 1'000'000] m. The mapping assumes a common datum with A1/A2.
 *
 * Each mapping owns no data: its optional A1 pointer is borrowed and is needed
 * only for mapped altitudes <= 86 km. A2 requires no A1 context. Evaluation
 * delegates the mapped altitude to bbtc_eb_ussa76_dispatch_<family>(), which
 * returns a tagged lower/upper result; no atmosphere property is recomputed
 * or converted. The boundary at exactly 86 km remains A1-owned and the next
 * representable value above it is A2-owned, subject to native input rounding.
 *
 * As with A1-P2, time is validated (finite, nonnegative seconds) but does not
 * vary this fixed reference atmosphere. Wind, sound-speed applicability in
 * the rarefied upper atmosphere, and environmental motion are OUT OF SCOPE.
 * Never treat an upper-region result as an EB5.1 four-field atmosphere sample.
 *
 * The mapping and result interfaces are experimental and build only with
 * BBTC_ENABLE_USSA76_A2_WORLD=ON, which requires A2_DISPATCH=ON and its
 * A1/A2 prerequisites. This is not a released ABI commitment.
 */
#ifndef BBTC_EXTERNAL_BALLISTICS_USSA76_WORLD_H
#define BBTC_EXTERNAL_BALLISTICS_USSA76_WORLD_H

#include <bbtc/external_ballistics/ussa76_dispatch.h>
#include <bbtc/external_ballistics/vector.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Borrowed A1 model and local affine-height mapping, in native float.
 *
 * @note All members must be immutable for the duration of a call. Multiple
 * threads may share the mapping after synchronized publication, provided the
 * borrowed lower_context (when required) is kept alive and immutable too.
 * The struct may be stack-allocated; there is no initialization function.
 */
typedef struct bbtc_eb_ussa76_world_float_t
{
    /** Required for mapped LOW-altitude calls; may be NULL for UPPER calls. */
    const bbtc_eb_ussa76_a1_float_t* lower_context;

    /** Caller-defined point p0, in world metres. */
    bbtc_eb_vec3_float_t origin_world_m;

    /** Caller-defined up direction, unitless with squared norm near unity. */
    bbtc_eb_vec3_float_t up_world_unit;

    /** Geometric altitude Z0 assigned to the origin, in metres. */
    float origin_geometric_altitude_m;
} bbtc_eb_ussa76_world_float_t;

/** @brief Native-double mapping with identical units and ownership rules. */
typedef struct bbtc_eb_ussa76_world_double_t
{
    const bbtc_eb_ussa76_a1_double_t* lower_context;
    bbtc_eb_vec3_double_t origin_world_m;
    bbtc_eb_vec3_double_t up_world_unit;
    double origin_geometric_altitude_m;
} bbtc_eb_ussa76_world_double_t;

/** @brief Native-long-double mapping; no narrowing through double. */
typedef struct bbtc_eb_ussa76_world_long_double_t
{
    const bbtc_eb_ussa76_a1_long_double_t* lower_context;
    bbtc_eb_vec3_long_double_t origin_world_m;
    bbtc_eb_vec3_long_double_t up_world_unit;
    long double origin_geometric_altitude_m;
} bbtc_eb_ussa76_world_long_double_t;

/**
 * @brief Evaluate a USSA76 atmosphere sample at a caller-supplied world point.
 *
 * @details Validation precedence matches the existing A1 world adapter:
 * (1) null output, then clear complete output to exact positive zero;
 * (2) null mapping/position pointer;
 * (3) request NaN before infinity, then negative time;
 * (4) mapping NaN before infinity, scanning origin/up/reference altitude;
 * (5) FE_TONEAREST requirement;
 * (6) supplied up-vector squared norm within 16*FLT_EPSILON of one;
 * (7) checked native subtraction, multiplication, sum, and altitude addition;
 * (8) original direct-dispatch status including domain/model checks.
 *
 * No implicit re-normalization occurs. Invalid finite unit-up vectors return
 * INCONSISTENT_CONFIGURATION. Finite inputs causing overflow in mapping
 * arithmetic return NUMERICAL_FAILURE, not OUTSIDE_DOMAIN. A well-formed
 * finite altitude outside the standard's [0, 1'000'000] m range returns
 * OUTSIDE_DOMAIN, inherited from the direct dispatcher. The A1 context is
 * NOT dereferenced for an upper-region query; for a lower-region query it
 * must be initialized by bbtc_eb_ussa76_a1_init_float().
 *
 * Floating-point operations are ordered as ((dx*ux)+(dy*uy))+(dz*uz), then
 * Z0+projection, using the calling family throughout. With large translated
 * coordinates subtraction can lose small displacements; the API does not
 * silently correct cancellation. The origin and position should be chosen
 * to give adequate numerical resolution in the desired frame. Exact 86 km
 * classification requires the mapped altitude itself be representable.
 *
 * No output storage may overlap with the mapping or input position. On an
 * unsuccessful call region is NONE and both lower and upper samples contain
 * exact positive zero, regardless of previous destination content. Padding
 * bytes are not part of that guarantee. No heap allocation or mutable global
 * state is introduced. The caller must keep FE_TONEAREST active for the call;
 * ordinary floating-point exception flags may change and are not restored.
 *
 * @param mapping Required immutable borrowed mapping record.
 * @param position_world_m Required query position in the same metre-valued frame.
 * @param time_s Simulation time in seconds; finite and nonnegative.
 * @param out_sample Required nonaliasing tagged A1/A2 result destination.
 * @return INVALID_ARGUMENT, NAN_INPUT, NONFINITE_INPUT, OUTSIDE_DOMAIN,
 *         UNSUPPORTED_MODEL_OR_OPTION, INCONSISTENT_CONFIGURATION,
 *         NUMERICAL_FAILURE, or direct A1/A2 result status.
 */
bbtc_status_e bbtc_eb_ussa76_world_evaluate_float(
    const bbtc_eb_ussa76_world_float_t* mapping,
    const bbtc_eb_vec3_float_t* position_world_m,
    float time_s,
    bbtc_eb_ussa76_dispatch_sample_float_t* out_sample
);

/**
 * @brief Evaluate native-double world coordinates using the same contract.
 * @param mapping Required borrowed double mapping.
 * @param position_world_m Required double world position in metres.
 * @param time_s Finite nonnegative simulation time in seconds.
 * @param out_sample Required double tagged output, zero on failure.
 * @return Same validation and delegated model statuses as float.
 */
bbtc_status_e bbtc_eb_ussa76_world_evaluate_double(
    const bbtc_eb_ussa76_world_double_t* mapping,
    const bbtc_eb_vec3_double_t* position_world_m,
    double time_s,
    bbtc_eb_ussa76_dispatch_sample_double_t* out_sample
);

/**
 * @brief Evaluate native-long-double world coordinates without demotion.
 * @param mapping Required borrowed long-double mapping.
 * @param position_world_m Required long-double world position in metres.
 * @param time_s Finite nonnegative simulation time in seconds.
 * @param out_sample Required long-double tagged output, zero on failure.
 * @return Same validation and delegated model statuses as float.
 */
bbtc_status_e bbtc_eb_ussa76_world_evaluate_long_double(
    const bbtc_eb_ussa76_world_long_double_t* mapping,
    const bbtc_eb_vec3_long_double_t* position_world_m,
    long double time_s,
    bbtc_eb_ussa76_dispatch_sample_long_double_t* out_sample
);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_USSA76_WORLD_H */
