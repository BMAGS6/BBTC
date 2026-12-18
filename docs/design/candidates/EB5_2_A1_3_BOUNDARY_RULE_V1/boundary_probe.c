/**
 * @file boundary_probe.c
 * @brief Native C23 audit of geopotential layer selection.
 *
 * @details
 * The existing experimental A1 atmosphere evaluator selects a USSA76 layer
 * by evaluating
 *
 *     H(z) = R_e * z / (R_e + z)
 *
 * in the requested native floating-point family, then comparing its rounded
 * result with the source-defined geopotential boundaries.
 *
 * This independent *diagnostic* reproduces precisely that comparison, but
 * does not evaluate any atmospheric output (pressure, temperature, density,
 * acoustic coefficient). Its purpose is to expose cases where rounded H(z)
 * crosses a layer boundary despite the exact rational H(z) being on the other
 * side. Python checks the mathematically exact result independently.
 *
 * Input:  FAMILY <TAB> EXACT_HEXADECIMAL_GEOMETRIC_ALTITUDE <NEWLINE>
 * Output: FAMILY <TAB> INPUT_HEX <TAB> NATIVE_H_HEX <TAB> NATIVE_LAYER
 *
 * Native layer 0..6 denotes USSA76's seven lower-atmosphere regions.
 * Native layer -1 denotes a value outside the closed geometric [0,86000] m
 * domain. No weather data, BBTC production code, network, or file I/O other
 * than standard input/output is required. FE_TONEAREST is mandatory.
 *
 * The C23 decimal digit separators used below are intentional. Every
 * atmosphere constant retains a native-family suffix to avoid inadvertent
 * demotion or promotion through a different floating-point family.
 */
#include <errno.h>
#include <fenv.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define A13_EARTH_RADIUS_F 6'356'766.0f
#define A13_EARTH_RADIUS_D 6'356'766.0
#define A13_EARTH_RADIUS_L 6'356'766.0L
#define A13_GEOMETRIC_LIMIT_F 86'000.0f
#define A13_GEOMETRIC_LIMIT_D 86'000.0
#define A13_GEOMETRIC_LIMIT_L 86'000.0L

/**
 * @brief Return a source-defined native layer from rounded geopotential H.
 * @param h_m Finite, native-precision geopotential altitude in metres.
 * @return Layer index in the closed lower-model range (0..6).
 * @note A layer begins at its geopotential base, including equality.
 */
static int
layer_f(float h_m)
{
    int layer = 0;
    if (h_m >= 11'000.0f) layer = 1;
    if (h_m >= 20'000.0f) layer = 2;
    if (h_m >= 32'000.0f) layer = 3;
    if (h_m >= 47'000.0f) layer = 4;
    if (h_m >= 51'000.0f) layer = 5;
    if (h_m >= 71'000.0f) layer = 6;
    return layer;
}

/** @brief Double analogue of layer_f(), using only double constants. */
static int
layer_d(double h_m)
{
    int layer = 0;
    if (h_m >= 11'000.0) layer = 1;
    if (h_m >= 20'000.0) layer = 2;
    if (h_m >= 32'000.0) layer = 3;
    if (h_m >= 47'000.0) layer = 4;
    if (h_m >= 51'000.0) layer = 5;
    if (h_m >= 71'000.0) layer = 6;
    return layer;
}

/** @brief Extended-precision analogue, with no double intermediates. */
static int
layer_l(long double h_m)
{
    int layer = 0;
    if (h_m >= 11'000.0L) layer = 1;
    if (h_m >= 20'000.0L) layer = 2;
    if (h_m >= 32'000.0L) layer = 3;
    if (h_m >= 47'000.0L) layer = 4;
    if (h_m >= 51'000.0L) layer = 5;
    if (h_m >= 71'000.0L) layer = 6;
    return layer;
}

/**
 * @brief Parse exact native inputs, retaining their native C representations.
 *
 * @details The caller sends either a decimal boundary seed or an exact %a
 * hexadecimal altitude. strtof/strtod/strtold are invoked independently: a
 * long-double altitude is NEVER first parsed to double. ERANGE from a valid
 * subnormal input is permitted because the boundary audit deliberately
 * includes the immediate negative neighbors of zero. Reject NaNs/infinities
 * and extra trailing characters. Conversion errno is captured immediately.
 *
 * @return EXIT_SUCCESS for every valid line; EXIT_FAILURE otherwise.
 */
int
main(int argc, char** argv)
{
    if (fegetround() != FE_TONEAREST)
    {
        fputs("FE_TONEAREST is required\n", stderr);
        return EXIT_FAILURE;
    }

    if (argc == 2 && strcmp(argv[1], "--profile") == 0)
    {
        printf("float,%d,%d,%zu\n", FLT_RADIX, FLT_MANT_DIG, sizeof(float));
        printf("double,%d,%d,%zu\n", FLT_RADIX, DBL_MANT_DIG, sizeof(double));
        printf("long_double,%d,%d,%zu\n", FLT_RADIX, LDBL_MANT_DIG, sizeof(long double));
        return EXIT_SUCCESS;
    }
    if (argc != 1)
        return EXIT_FAILURE;

    char line[256];
    while (fgets(line, sizeof line, stdin) != NULL)
    {
        char family[32];
        char number[160];
        char trailing[2];
        char* end = NULL;

        if (strchr(line, '\n') == NULL && !feof(stdin))
        {
            fputs("Truncated request line\n", stderr);
            return EXIT_FAILURE;
        }
        if (sscanf(line, "%31s %159s %1s", family, number, trailing) != 2)
        {
            fputs("Malformed boundary request\n", stderr);
            return EXIT_FAILURE;
        }

        if (strcmp(family, "float") == 0)
        {
            errno = 0;
            const float z = strtof(number, &end);
            const int parse_errno = errno;
            if (end == number || *end != '\0' || !isfinite(z)
                || (parse_errno != 0 && parse_errno != ERANGE))
            {
                fputs("Invalid float altitude\n", stderr);
                return EXIT_FAILURE;
            }
            const int in_domain = z >= 0.0f && z <= A13_GEOMETRIC_LIMIT_F;
            const float h = in_domain
                ? A13_EARTH_RADIUS_F * z / (A13_EARTH_RADIUS_F + z)
                : 0.0f;
            printf("float\t%a\t%a\t%d\n", (double)z, (double)h,
                   in_domain ? layer_f(h) : -1);
        }
        else if (strcmp(family, "double") == 0)
        {
            errno = 0;
            const double z = strtod(number, &end);
            const int parse_errno = errno;
            if (end == number || *end != '\0' || !isfinite(z)
                || (parse_errno != 0 && parse_errno != ERANGE))
            {
                fputs("Invalid double altitude\n", stderr);
                return EXIT_FAILURE;
            }
            const int in_domain = z >= 0.0 && z <= A13_GEOMETRIC_LIMIT_D;
            const double h = in_domain
                ? A13_EARTH_RADIUS_D * z / (A13_EARTH_RADIUS_D + z)
                : 0.0;
            printf("double\t%a\t%a\t%d\n", z, h,
                   in_domain ? layer_d(h) : -1);
        }
        else if (strcmp(family, "long_double") == 0)
        {
            errno = 0;
            const long double z = strtold(number, &end);
            const int parse_errno = errno;
            if (end == number || *end != '\0' || !isfinite(z)
                || (parse_errno != 0 && parse_errno != ERANGE))
            {
                fputs("Invalid long-double altitude\n", stderr);
                return EXIT_FAILURE;
            }
            const int in_domain = z >= 0.0L && z <= A13_GEOMETRIC_LIMIT_L;
            const long double h = in_domain
                ? A13_EARTH_RADIUS_L * z / (A13_EARTH_RADIUS_L + z)
                : 0.0L;
            printf("long_double\t%La\t%La\t%d\n", z, h,
                   in_domain ? layer_l(h) : -1);
        }
        else
        {
            fputs("Unknown native floating-point family\n", stderr);
            return EXIT_FAILURE;
        }
        if (ferror(stdout))
            return EXIT_FAILURE;
    }

    if (ferror(stdin) || ferror(stdout))
        return EXIT_FAILURE;
    return EXIT_SUCCESS;
}
