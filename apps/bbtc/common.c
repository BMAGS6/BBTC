/**
 * @file color.c
 * @brief Shared CLI helpers implementation.
 */

#include "common.h"
#include "color.h"

#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <errno.h>
#include <string.h>
#include <ctype.h>
#include <math.h>


/**
 * @brief Heuristic: does this argv entry look like an option, not a value?
 *
 * Used to distinguish `--key value` (value follows) from `--key --other`
 * (flag, next token is another option). A single dash followed by a
 * non-digit is treated as an option (short flag like `-h`). Negative
 * numbers (`-100`, `-0.5`) are treated as values.
 */
static bool is_flag_like(const char* arg)
{
    if (arg[0] != '-')
        return false;

    if (arg[1] == '\0')
        return false;           /* "-" alone, not treated as a flag */

    if (arg[1] == '-')
        return true;            /* "--..." is a long option */

    if (isdigit((unsigned char)arg[1]))
        return false;           /* "-100" is a negative number */

    return true;                /* "-x" is a short option */
}


int bbtc_cli_next_opt(const int argc, char* const argv[], int* const index,
                      char* const keybuf, const size_t keybuf_len,
                      const char** out_value)
{
    const char* const arg = argv[*index];

    if (arg[0] != '-' || arg[1] != '-')
        return 0;

    const char* const name = arg + 2;
    if (name[0] == '\0')
        return -1;                      /* bare "--" is not a valid option */

    const char* const eq = strchr(name, '=');
    if (eq != NULL)
    {
        /* --key=value */
        const size_t len = (size_t)(eq - name);
        if (len >= keybuf_len)
            return -1;

        memcpy(keybuf, name, len);

        keybuf[len] = '\0';

        *out_value = eq + 1;

        (*index)++;

        return 1;
    }

    /* --key, maybe followed by value */
    const size_t len = strlen(name);
    if (len >= keybuf_len)
        return -1;

    memcpy(keybuf, name, len);
    keybuf[len] = '\0';

    if (*index + 1 < argc && !is_flag_like(argv[*index + 1]))
    {
        *out_value = argv[*index + 1];
        *index += 2;
    }
    else
    {
        *out_value = NULL;
        (*index)++;
    }

    return 1;
}


bool bbtc_cli_parse_double(const char* const s, double* const out)
{
    if (s == NULL || s[0] == '\0')
        return false;

    char* end = NULL;
    errno = 0;
    const double v = strtod(s, &end);

    if (end == s || *end != '\0')
        return false;
    if (!isfinite(v))
        return false;

    *out = v;
    return true;
}


bool bbtc_cli_parse_model(const char* const s,
                          bbtc_eb_reference_drag_model_e* const out)
{
    if (strcmp(s, "G1")  == 0) { *out = BBTC_EB_REFERENCE_DRAG_G1;  return true; }
    if (strcmp(s, "G2")  == 0) { *out = BBTC_EB_REFERENCE_DRAG_G2;  return true; }
    if (strcmp(s, "G5")  == 0) { *out = BBTC_EB_REFERENCE_DRAG_G5;  return true; }
    if (strcmp(s, "G6")  == 0) { *out = BBTC_EB_REFERENCE_DRAG_G6;  return true; }
    if (strcmp(s, "G7")  == 0) { *out = BBTC_EB_REFERENCE_DRAG_G7;  return true; }
    if (strcmp(s, "G8")  == 0) { *out = BBTC_EB_REFERENCE_DRAG_G8;  return true; }
    if (strcmp(s, "GI")  == 0) { *out = BBTC_EB_REFERENCE_DRAG_GI;  return true; }
    if (strcmp(s, "GL")  == 0) { *out = BBTC_EB_REFERENCE_DRAG_GL;  return true; }
    if (strcmp(s, "GS")  == 0) { *out = BBTC_EB_REFERENCE_DRAG_GS;  return true; }
    if (strcmp(s, "RA4") == 0) { *out = BBTC_EB_REFERENCE_DRAG_RA4; return true; }
    return false;
}


const char* bbtc_cli_status_string(const bbtc_status_e status)
{
    switch (status)
    {
        case BBTC_STATUS_SUCCESS:
            return "success";
        case BBTC_STATUS_INVALID_ARGUMENT:
            return "invalid argument";
        case BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION:
            return "unsupported model or option";
        case BBTC_STATUS_NAN_INPUT:
            return "NaN input";
        case BBTC_STATUS_NONFINITE_INPUT:
            return "nonfinite input";
        case BBTC_STATUS_OUTSIDE_DOMAIN:
            return "outside domain";
        case BBTC_STATUS_INCONSISTENT_CONFIGURATION:
            return "inconsistent configuration";
        case BBTC_STATUS_NUMERICAL_FAILURE:
            return "numerical failure";
        default:
            return "unknown status";
    }
}


void bbtc_cli_error(const char* const fmt, ...)
{
    fprintf(stderr, "%serror%s: ",
            bbtc_c(BBTC_C_RED), bbtc_c(BBTC_C_RESET));

    va_list ap;
    va_start(ap, fmt);

        vfprintf(stderr, fmt, ap);

    va_end(ap);

    fputs("\n", stderr);
}


void bbtc_cli_warn(const char* const fmt, ...)
{
    fprintf(stderr, "%swarning%s: ",
            bbtc_c(BBTC_C_YELLOW), bbtc_c(BBTC_C_RESET));

    va_list ap;
    va_start(ap, fmt);

        vfprintf(stderr, fmt, ap);

    va_end(ap);

    fputs("\n", stderr);
}
