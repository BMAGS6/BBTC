/**
 * @file stress_probe.c
 * @brief Native C23 geometric-altitude neighbor generator for A1 stress testing.
 *
 * @details
 * This program has NO atmospheric equations, projectile logic, BBTC linkage,
 * mutable model state, or implicit networking. Its sole purpose is to convert
 * each independent high-precision decimal altitude to EACH native floating
 * family and discover exact neighboring inputs using that family's nextafter.
 *
 * Data protocol (stdin): "case_identifier<TAB>decimal_metres<NEWLINE>".
 * Data protocol (stdout): CSV case_id,family,offset,exact_hex_altitude_m.
 * Offsets -4,-1,0,+1,+4 are successive representable floating-point numbers;
 * they are NOT fixed distances in metres. All values are printed in C99/C23
 * exact hexadecimal floating-point syntax. Float is promoted to double only
 * for the %a varargs conversion, which preserves its EXACT binary value.
 *
 * The Python reference independently decodes the hexadecimal numbers into
 * Decimal, never through Python binary64. The C23 probe does not decide
 * atmospheric domain validity; negative neighbors of zero, and numbers above
 * 86,000 m, are intentionally retained for validation failure testing.
 *
 * Compile with -std=c23 -fno-fast-math -ffp-contract=off -lm. The driver
 * expects FE_TONEAREST and requires a modern C23 compiler/libm.
 */

#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <math.h>
#include <fenv.h>
#include <string.h>

#define INPUT_BUFFER_BYTES 256
#define IDENTIFIER_BYTES    96
#define ALTITUDE_BYTES     128

/**
 * @brief Return whether a test identifier is a nonempty CSV-safe ASCII word.
 *
 * The generator creates these tokens; rejecting punctuation protects the
 * machine-readable output format even if an unexpected input is supplied.
 *
 * @param identifier NUL-terminated candidate case identifier.
 * @return Nonzero for ASCII letters, ASCII digits, and underscores only.
 */
static int
valid_identifier(const char* identifier)
{
    if (identifier == NULL || *identifier == '\0')
        return 0;

    for (const unsigned char* p = (const unsigned char*)identifier; *p != '\0'; ++p)
    {
        const int letter = (*p >= 'A' && *p <= 'Z') || (*p >= 'a' && *p <= 'z');
        const int digit = *p >= '0' && *p <= '9';

        if (!letter && !digit && *p != '_')
            return 0;
    }

    return 1;
}

/**
 * @brief Compute the nth representable neighbor of a native float altitude.
 *
 * @param altitude_m Finite altitude rounded independently with strtof().
 * @param offset Signed number of native nextafterf steps (bounded to +/-4).
 * @return Exact float neighbor, potentially outside the atmospheric domain.
 */
static float
float_neighbor(float altitude_m, int offset)
{
    const float direction = offset < 0 ? -INFINITY : INFINITY;
    const int steps       = offset < 0 ? -offset   : offset;

    for (int i = 0; i < steps; ++i)
        altitude_m = nextafterf(altitude_m, direction);

    return altitude_m;
}

/** @brief Compute the nth nextafter neighbor without demoting double. */
static double
double_neighbor(double altitude_m, int offset)
{
    const double direction = offset < 0 ? -INFINITY : INFINITY;
    const int steps        = offset < 0 ? -offset   : offset;

    for (int i = 0; i < steps; ++i)
        altitude_m = nextafter(altitude_m, direction);

    return altitude_m;
}

/** @brief Compute the nth nextafterl neighbor without demoting long double. */
static long double
long_double_neighbor(long double altitude_m, int offset)
{
    const long double direction = offset < 0 ? -INFINITY : INFINITY;
    const int steps             = offset < 0 ? -offset   : offset;

    for (int i = 0; i < steps; ++i)
        altitude_m = nextafterl(altitude_m, direction);

    return altitude_m;
}

/**
 * @brief Read source-defined decimal altitudes and print exact native inputs.
 *
 * For EVERY row, the same decimal text is independently rounded with strtof,
 * strtod, and strtold. Parsing through double before casting would corrupt
 * the precision characterization of long double and is intentionally avoided.
 *
 * @return EXIT_SUCCESS only if all rows are framed, parsed, and emitted.
 */
int
main(void)
{
    if (fegetround() != FE_TONEAREST)
    {
        fputs("FE_TONEAREST rounding mode required\n", stderr);
        return EXIT_FAILURE;
    }

    static const int offsets[] = {-4, -1, 0, 1, 4};
    char line[INPUT_BUFFER_BYTES];

    puts("case_id,family,offset,exact_hex_altitude_m");

    while (fgets(line, sizeof line, stdin) != NULL)
    {
        char  identifier[IDENTIFIER_BYTES];
        char  decimal_altitude[ALTITUDE_BYTES];
        char  trailing[2];
        char* end = NULL;
        int   captured_errno;

        /* Reject a truncated line instead of parsing its initial fragment. */
        if (strchr(line, '\n') == NULL && !feof(stdin))
        {
            fputs("Unterminated or oversized request\n", stderr);
            return EXIT_FAILURE;
        }

        if (sscanf(line, "%95s %127s %1s", identifier, decimal_altitude, trailing) != 2
         || !valid_identifier(identifier))
        {
            fputs("Malformed case identifier or altitude\n", stderr);
            return EXIT_FAILURE;
        }

        errno = 0;
        const float altitude_f = strtof(decimal_altitude, &end);

        captured_errno = errno;

        if (captured_errno != 0
         || end == decimal_altitude
         || *end != '\0'
         || !isfinite(altitude_f))
        {
            fputs("Invalid float input\n", stderr);
            return EXIT_FAILURE;
        }

        errno = 0;
        const double altitude_d = strtod(decimal_altitude, &end);

        captured_errno = errno;

        if (captured_errno != 0
         || end == decimal_altitude
         || *end != '\0'
         || !isfinite(altitude_d))
        {
            fputs("Invalid double input\n", stderr);
            return EXIT_FAILURE;
        }

        errno = 0;
        const long double altitude_l = strtold(decimal_altitude, &end);

        captured_errno = errno;

        if (captured_errno != 0
         || end == decimal_altitude
         || *end != '\0'
         || !isfinite(altitude_l))
        {
            fputs("Invalid long-double input\n", stderr);
            return EXIT_FAILURE;
        }

        for (size_t i = 0; i < sizeof offsets / sizeof offsets[0]; ++i)
        {
            const int offset = offsets[i];

            printf("%s,float,%d,%a\n", identifier, offset,
                   (double)float_neighbor(altitude_f, offset));
        }

        for (size_t i = 0; i < sizeof offsets / sizeof offsets[0]; ++i)
        {
            const int offset = offsets[i];
            printf("%s,double,%d,%a\n", identifier, offset,
                   double_neighbor(altitude_d, offset));
        }

        for (size_t i = 0; i < sizeof offsets / sizeof offsets[0]; ++i)
        {
            const int offset = offsets[i];
            printf("%s,long_double,%d,%La\n", identifier, offset,
                   long_double_neighbor(altitude_l, offset));
        }
    }

    if (ferror(stdin) || ferror(stdout))
    {
        fputs("Input/output stream error\n", stderr);
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
