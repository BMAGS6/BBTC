/**
 * @file
 * @brief Explicit, opt-in direct USSA76 lower/upper geometric-altitude dispatcher.
 *
 * @details EB5.2 A2-P4a integration candidate. This is a DISPATCH contract,
 * not a new atmosphere equation. It owns no atmosphere parameters and performs
 * no numerical interpolation, smoothing, blending, or conversion between A1
 * and A2 result models. It selects the existing A1 source-defined lower
 * atmosphere on [0, 86'000] m and the existing A2 neutral-species atmosphere
 * on (86'000, 1'000'000] m. At precisely 86'000 m A1 owns the sample;
 * callers can independently evaluate the A2 model at 86'000 m to examine
 * the source's handoff values.
 *
 * A1 and A2 do NOT expose interchangeable measurements. A1 supplies the
 * established four-field continuum-oriented atmosphere sample: kinetic
 * temperature, pressure, mass density, and a *formal* sound-speed coefficient.
 * A2 supplies a source-defined kinetic temperature, individual neutral-species
 * populations, total number density, and total mass density, with an explicit
 * species-availability mask, but NO sound-speed or continuum closure.
 *
 * This dispatcher deliberately returns two separate result records and an
 * unambiguous active-region discriminator. Exactly one record is active on
 * success. The inactive record's numeric members and availability mask are
 * exact positive zero, NOT interpolated or inferred values. In particular,
 * a zero inactive-A2 population is NOT a claim that a gas is absent.
 *
 * For the standard's published rounded constants, the two independent
 * models are not necessarily bit-for-bit continuous at 86 km. No artificial
 * continuity correction, temperature offset, or pressure fitting is applied.
 * The source's physical applicability and numerical qualification remain
 * distinct from successful function evaluation.
 *
 * Each input altitude is GEOMETRIC height in metres relative to the same
 * USSA76 reference surface. This function does not map world positions,
 * compute geodetic altitude, evaluate weather, synthesize wind, or determine
 * whether continuum aerodynamics is valid. The existing A1 world-position
 * adapter remains independent and constrained to A1's 0-86 km domain.
 *
 * Compilation requires ALL THREE opt-ins:
 * BBTC_ENABLE_USSA76_A1, BBTC_ENABLE_USSA76_A2_RESULT (which requires
 * A2_SPECIES and A2_TEMPERATURE), and BBTC_ENABLE_USSA76_A2_DISPATCH.
 * This header is a candidate interface, not a released ABI commitment.
 * The initial implementation targets the qualified Linux/x86-64 floating
 * formats and the FE_TONEAREST environment used by the underlying models.
 */
#ifndef BBTC_EXTERNAL_BALLISTICS_USSA76_DISPATCH_H
#define BBTC_EXTERNAL_BALLISTICS_USSA76_DISPATCH_H

#include <bbtc/external_ballistics/ussa76_a1.h>
#include <bbtc/external_ballistics/ussa76_a2.h>
#include <bbtc/status.h>

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Defines which of the two unmodified atmospheric result contracts is active.
 *
 * NONE denotes invalid/empty output. LOWER or UPPER must not be inferred
 * from the inactive fields: only the discriminator determines which sample
 * is valid. Numeric values are fixed in this candidate but not a released ABI.
 */
typedef enum bbtc_eb_ussa76_region_e : uint8_t
{
    BBTC_EB_USSA76_REGION_NONE  = 0,
    BBTC_EB_USSA76_REGION_LOWER = 1,
    BBTC_EB_USSA76_REGION_UPPER = 2
} bbtc_eb_ussa76_region_e;

/**
 * @brief Complete direct-dispatch result for a native-float altitude input.
 *
 * @details The records are intentionally not a C union. Each member is
 * addressable without type punning, and the inactive record is fully zeroed.
 * A caller must inspect region before reading the corresponding active record.
 * Members are ordered with the larger, more-aligned upper record first;
 * padding bytes are unspecified and must not be serialized or compared.
 */
typedef struct bbtc_eb_ussa76_dispatch_sample_float_t
{
    /** Defined only when region is UPPER (86 km < Z <= 1000 km). */
    bbtc_eb_ussa76_a2_sample_float_t upper;

    /** Defined only when region is LOWER (0 <= Z <= 86 km). */
    bbtc_eb_atmosphere_sample_float_t lower;

    /** Explicit identification of the active record, or NONE on failure. */
    bbtc_eb_ussa76_region_e region;
} bbtc_eb_ussa76_dispatch_sample_float_t;

/** @brief Native-double result with the same ownership and tag semantics. */
typedef struct bbtc_eb_ussa76_dispatch_sample_double_t
{
    /** Only valid when region is UPPER. */
    bbtc_eb_ussa76_a2_sample_double_t upper;

    /** Only valid when region is LOWER. */
    bbtc_eb_atmosphere_sample_double_t lower;

    /** LOWER, UPPER, or NONE. */
    bbtc_eb_ussa76_region_e region;
} bbtc_eb_ussa76_dispatch_sample_double_t;

/** @brief Native-long-double result; no intermediate narrowing to double. */
typedef struct bbtc_eb_ussa76_dispatch_sample_long_double_t
{
    /** Only valid when region is UPPER. */
    bbtc_eb_ussa76_a2_sample_long_double_t upper;

    /** Only valid when region is LOWER. */
    bbtc_eb_atmosphere_sample_long_double_t lower;

    /** LOWER, UPPER, or NONE. */
    bbtc_eb_ussa76_region_e region;
} bbtc_eb_ussa76_dispatch_sample_long_double_t;

/**
 * @brief Evaluate USSA76 across the lower/upper geometric-altitude split.
 *
 * @details Selection is carried out in the SAME native precision as the
 * altitude input; no cast through double is made. The 86 km boundary belongs
 * to A1 (<=), and its immediate representable successor belongs to A2 (>).
 * Thus a correctly initialized A1 context is required only for LOWER calls.
 * For UPPER calls lower_context may be null: the standalone A2 result does
 * not read or depend on it, which preserves A2's independent usability.
 *
 * Validation order: null output, NaN input, infinite input, geometric
 * altitude outside [0, 1'000'000] m; then the underlying model validates
 * lower_context (A1 only) and its rounding mode/ABI. No explicit selection
 * of a fallback model occurs after any error. Underlying status codes are
 * returned without alteration. A nonnull output is initialized to an exact
 * positive-zero empty result before any input classification, and stays
 * empty on all errors (region=NONE, both records zero, no availability bits).
 *
 * Inputs and output storage must not overlap. The caller retains ownership
 * of an A1 context and must keep it initialized, alive, and immutable during
 * a LOWER call. Concurrency requires prior synchronized publication of the
 * context; multiple read-only evaluations are reentrant. A2 has no context.
 * FE_TONEAREST must remain active during evaluation, and the host must not
 * enable traps that the native atmospheric kernels do not support. Floating
 * exception flags may be raised and are not restored by the dispatcher.
 *
 * @param lower_context Borrowed, initialized A1 float context for Z <= 86 km;
 *        unused and permitted null for Z > 86 km.
 * @param geometric_altitude_m Finite geometric altitude, in metres, closed
 *        domain [0, 1'000'000]. Not geopotential height or a world-space axis.
 * @param out_sample Required writable destination; exact zero on all errors.
 * @return SUCCESS for a valid active result; INVALID_ARGUMENT for a null
 *         output or invalid required A1 context; NAN_INPUT, NONFINITE_INPUT,
 *         OUTSIDE_DOMAIN for corresponding altitude errors; or the original
 *         lower/upper numerical, ABI, or floating-environment status.
 */
bbtc_status_e bbtc_eb_ussa76_dispatch_float(
    const bbtc_eb_ussa76_a1_float_t* lower_context,
    float geometric_altitude_m,
    bbtc_eb_ussa76_dispatch_sample_float_t* out_sample
);

/**
 * @brief Native-double dispatcher, with the same 86 km ownership, input
 * classification, context requirements, zero-on-error and no-fallback policy.
 * @param lower_context Borrowed, initialized A1 context only when Z <= 86 km.
 * @param geometric_altitude_m Geometric altitude in metres, [0, 1'000'000].
 * @param out_sample Required nonaliasing destination.
 * @return Success or the exact original input/model status as documented above.
 */
bbtc_status_e bbtc_eb_ussa76_dispatch_double(
    const bbtc_eb_ussa76_a1_double_t* lower_context,
    double geometric_altitude_m,
    bbtc_eb_ussa76_dispatch_sample_double_t* out_sample
);

/**
 * @brief Native-long-double dispatcher; never narrows a long-double altitude.
 * @param lower_context Borrowed, initialized A1 context only when Z <= 86 km.
 * @param geometric_altitude_m Geometric altitude in metres, [0, 1'000'000].
 * @param out_sample Required nonaliasing destination.
 * @return Success or the exact original input/model status as documented above.
 */
bbtc_status_e bbtc_eb_ussa76_dispatch_long_double(
    const bbtc_eb_ussa76_a1_long_double_t* lower_context,
    long double geometric_altitude_m,
    bbtc_eb_ussa76_dispatch_sample_long_double_t* out_sample
);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_USSA76_DISPATCH_H */
