/**
 * @file trajectory_export.h
 * @brief Trajectory-1: text export of trajectory samples.
 *
 * Formats a completed trajectory's sample array as CSV, TSV, or JSON.
 * The library remains I/O-free: formatting is delegated through a caller
 * write callback so the caller decides whether output goes to stdout, a
 * file, a memory buffer, or a game log.
 *
 * The export writes only the sample array, not the result metadata
 * (termination reason, final state, derived metrics). Callers that want a
 * human-readable summary alongside the data should format it themselves
 * from the result record.
 *
 * @par Formats
 *
 * CSV and TSV: one header row, one data row per sample. Full precision is
 * used so the file round-trips: `%.17g` for double, `%.9g` for float,
 * `%.21Lg` for long double.
 *
 * JSON: an array of objects, one per sample, with named fields. Precision
 * matches the CSV writer.
 *
 * @par Callback contract
 *
 * The write callback is invoked zero or more times per export call. Each
 * call delivers a chunk of text. The callback must return
 * `BBTC_STATUS_SUCCESS` if it consumed the data; any other return value
 * propagates as the export's return status. The export never allocates
 * beyond its own small stack buffer and never performs I/O.
 */
#ifndef BBTC_EXTERNAL_BALLISTICS_TRAJECTORY_EXPORT_H
#define BBTC_EXTERNAL_BALLISTICS_TRAJECTORY_EXPORT_H 1

#include <bbtc/external_ballistics/trajectory.h>
#include <bbtc/status.h>

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
    extern "C" {
#endif

/**
 * @brief Callback that consumes one chunk of formatted text.
 *
 * @param user_data Opaque pointer provided to the export function.
 * @param data Pointer to a chunk of text (not null-terminated).
 * @param length Number of bytes in the chunk.
 * @return BBTC_STATUS_SUCCESS if consumed; any other value aborts the
 *         export and propagates as its return status.
 */
typedef bbtc_status_e (*bbtc_eb_trajectory_write_fn)(
    void* user_data,
    const char* data,
    size_t length);

/** @brief Output format for trajectory export. */
typedef enum bbtc_eb_trajectory_export_format : uint8_t
{
    /** Comma-separated values, one header + one row per sample. */
    BBTC_EB_TRAJECTORY_EXPORT_CSV = 0,

    /** Tab-separated values, one header + one row per sample. */
    BBTC_EB_TRAJECTORY_EXPORT_TSV = 1,

    /** JSON array of sample objects. */
    BBTC_EB_TRAJECTORY_EXPORT_JSON = 2
}
bbtc_eb_trajectory_export_format_e;

/**
 * @brief Export a native-float trajectory sample array.
 *
 * @param samples Borrowed sample array.
 * @param sample_count Number of samples in the array.
 * @param format Output format.
 * @param write_fn Nonnull callback receiving text chunks.
 * @param user_data Opaque pointer forwarded to `write_fn`.
 * @return BBTC_STATUS_SUCCESS if the export completed and every callback
 *         returned success; INVALID_ARGUMENT for null arguments; otherwise
 *         the callback's return status or a formatting failure.
 */
bbtc_status_e
bbtc_eb_trajectory_export_float(
    const bbtc_eb_trajectory_sample_float_t* samples,
    size_t sample_count,
    bbtc_eb_trajectory_export_format_e format,
    bbtc_eb_trajectory_write_fn write_fn,
    void* user_data);

/** @brief Native-double counterpart of ::bbtc_eb_trajectory_export_float. */
bbtc_status_e
bbtc_eb_trajectory_export_double(
    const bbtc_eb_trajectory_sample_double_t* samples,
    size_t sample_count,
    bbtc_eb_trajectory_export_format_e format,
    bbtc_eb_trajectory_write_fn write_fn,
    void* user_data);

/** @brief Native-long-double counterpart. */
bbtc_status_e
bbtc_eb_trajectory_export_long_double(
    const bbtc_eb_trajectory_sample_long_double_t* samples,
    size_t sample_count,
    bbtc_eb_trajectory_export_format_e format,
    bbtc_eb_trajectory_write_fn write_fn,
    void* user_data);

#ifdef __cplusplus
    } /* extern "C" */
#endif
#endif /* BBTC_EXTERNAL_BALLISTICS_TRAJECTORY_EXPORT_H */
