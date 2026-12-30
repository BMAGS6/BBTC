/**
 * @file color.c
 * @brief ANSI terminal color implementation.
 */

#include "color.h"

#include <stdio.h>
#include <stdlib.h>

#if defined(_WIN32)
#   include <io.h>
#   define BBTC_ISATTY(fd) (_isatty(fd) != 0)
#else
#   include <unistd.h>
#   define BBTC_ISATTY(fd) (isatty(fd) != 0)
#endif


static bool g_enabled = false;

static const char* const k_codes[] =
{
    [BBTC_C_NONE]    = "",
    [BBTC_C_RED]     = "\x1b[31m",
    [BBTC_C_GREEN]   = "\x1b[32m",
    [BBTC_C_YELLOW]  = "\x1b[33m",
    [BBTC_C_BLUE]    = "\x1b[34m",
    [BBTC_C_MAGENTA] = "\x1b[35m",
    [BBTC_C_CYAN]    = "\x1b[36m",
    [BBTC_C_BOLD]    = "\x1b[1m",
    [BBTC_C_DIM]     = "\x1b[2m",
    [BBTC_C_RESET]   = "\x1b[0m"
};


void bbtc_color_init(const bool force_enable, const int tty_check_fd)
{
    if (force_enable)
    {
        g_enabled = true;
        return;
    }

    /* Standard NO_COLOR convention: any nonempty value disables colors. */
    const char* const no_color = getenv("NO_COLOR");
    if (no_color != NULL && no_color[0] != '\0')
    {
        g_enabled = false;
        return;
    }

    g_enabled = BBTC_ISATTY(tty_check_fd);
}


void bbtc_color_set_enabled(const bool enabled)
{
    g_enabled = enabled;
}


const char* bbtc_c(const bbtc_color_e which)
{
    if (!g_enabled)
        return "";

    if ((size_t)which >= sizeof(k_codes) / sizeof(k_codes[0]))
        return "";

    return k_codes[which];
}


bool bbtc_color_is_enabled(void)
{
    return g_enabled;
}
