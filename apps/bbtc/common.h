/**
 * @file common.h
 * @brief Shared helpers for the bbtc CLI.
 *
 * Argument parsing, value parsing, status-to-string mapping, and colored
 * error/warning reporters. This is a private header for the CLI only;
 * the library has no visibility into it.
 */
#ifndef BBTC_CLI_COMMON_H
#define BBTC_CLI_COMMON_H 1

#include <bbtc/external_ballistics/reference_drag_catalog.h>
#include <bbtc/status.h>

#include <stddef.h>

#if defined(__STDC_VERSION__) && __STDC_VERSION__ < 202311L
#   include <stdbool.h>
#endif

#ifdef __cplusplus
    extern "C" {
#endif

/**
 * @brief Parse a single `--key[=value]` option from `argv[*index]`.
 *
 * Advances `*index` past the consumed arguments. The rule is:
 *
 *   - `--key=value` uses the explicit value;
 *   - `--key value` consumes `value` only if `value` does not itself
 *     look like an option (see below);
 *   - `--key` with no followed value is a flag (out_value = NULL);
 *   - a bare `--` (empty key) is an error.
 *
 * A "value that looks like an option" starts with `--`, or starts with
 * a single `-` followed by something that is not a digit. Negative
 * numbers (`-100`, `-0.5`) are treated as values, so `--origin-z -100`
 * works without needing `--origin-z=-100`.
 *
 * @param argc Argument count.
 * @param argv Argument vector.
 * @param[in,out] index Current position; advanced past consumed args.
 * @param[out] keybuf Receives the option name (without leading `--`).
 * @param keybuf_len Length of `keybuf`.
 * @param[out] out_value Receives the value, or NULL for a flag.
 * @return 1 on parse, 0 if the current arg is positional, -1 on error.
 */
int bbtc_cli_next_opt(int argc, char* const argv[], int* index,
                      char* keybuf, size_t keybuf_len,
                      const char** out_value);

/**
 * @brief Parse a strict base-10 double, requiring full consumption.
 *
 * Rejects NaN, infinity, empty strings, trailing garbage. Returns true
 * on success.
 */
bool bbtc_cli_parse_double(const char* s, double* out);

/**
 * @brief Parse a drag model name (G1, G2, G5, G6, G7, G8, GI, GL, GS, RA4).
 *
 * Case-sensitive, matching the canonical catalog names.
 */
bool bbtc_cli_parse_model(const char* s, bbtc_eb_reference_drag_model_e* out);

/**
 * @brief Map a status code to a short human-readable string.
 */
const char* bbtc_cli_status_string(bbtc_status_e status);

#if defined(__GNUC__) || defined(__clang__)
#   define BBTC_CLI_PRINTF(fmt_idx, arg_idx) \
        __attribute__((format(printf, fmt_idx, arg_idx)))
#else
#   define BBTC_CLI_PRINTF(fmt_idx, arg_idx)
#endif

/** @brief Print a red "error:" line to stderr. */
void bbtc_cli_error(const char* fmt, ...) BBTC_CLI_PRINTF(1, 2);

/** @brief Print a yellow "warning:" line to stderr. */
void bbtc_cli_warn(const char* fmt, ...) BBTC_CLI_PRINTF(1, 2);

#ifdef __cplusplus
    } /* extern "C" */
#endif
#endif /* BBTC_CLI_COMMON_H */
