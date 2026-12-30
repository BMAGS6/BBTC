/**
 * @file color.h
 * @brief ANSI terminal color support for the bbtc CLI.
 *
 * Coloring is disabled by default and enabled either when the output
 * stream is detected as a terminal or when the caller explicitly requests
 * it. This module centralizes the enable/disable decision so error,
 * warning, and summary output all agree on the current state.
 *
 * @par Color detection
 *
 * `bbtc_color_init(false, fd)` enables colors only if `fd` refers to a
 * terminal (via `isatty`). On Windows, `_isatty` and `_fileno` are used
 * through small platform macros.
 *
 * `bbtc_color_set_enabled()` overrides the detection decision. Subcommands
 * call it after parsing `--color` so an explicit `--color=always` or
 * `--color=never` wins regardless of tty status.
 *
 * `bbtc_c(which)` returns the escape sequence when colors are enabled and
 * the empty string otherwise. Emitting empty strings keeps callers free of
 * `if (enabled)` checks:
 *
 *     fprintf(stderr, "%serror%s: failed\n",
 *             bbtc_c(BBTC_C_RED), bbtc_c(BBTC_C_RESET));
 */
#ifndef BBTC_CLI_COLOR_H
#define BBTC_CLI_COLOR_H 1

#if defined(__STDC_VERSION__) && __STDC_VERSION__ < 202311L
#   include <stdbool.h>
#endif

#ifdef __cplusplus
    extern "C" {
#endif

/** @brief Named ANSI color codes plus reset. */
typedef enum bbtc_color
{
    BBTC_C_NONE = 0,
    BBTC_C_RED,
    BBTC_C_GREEN,
    BBTC_C_YELLOW,
    BBTC_C_BLUE,
    BBTC_C_MAGENTA,
    BBTC_C_CYAN,
    BBTC_C_BOLD,
    BBTC_C_DIM,
    BBTC_C_RESET
}
bbtc_color_e;

/**
 * @brief Initialize the color module.
 *
 * @param force_enable When true, colors are enabled unconditionally.
 * @param tty_check_fd When `force_enable` is false, colors are enabled
 *        only if this file descriptor is a terminal (1=stdout, 2=stderr).
 */
void bbtc_color_init(bool force_enable, int tty_check_fd);

/**
 * @brief Override the current enable/disable state.
 *
 * Used by subcommands after `--color=always` / `--color=never` is parsed.
 */
void bbtc_color_set_enabled(bool enabled);

/**
 * @brief Return the escape sequence for one color, or "" if disabled.
 */
const char* bbtc_c(bbtc_color_e which);

/**
 * @brief Return whether colors are currently enabled.
 */
bool bbtc_color_is_enabled(void);

#ifdef __cplusplus
    } /* extern "C" */
#endif
#endif /* BBTC_CLI_COLOR_H */
