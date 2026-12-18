/**
 * @file native_precision_probe.c
 * @brief Inspect C floating-point boundary neighbors independently of BBTC.
 *
 * @details
 * This program does NOT calculate atmospheric states, model projectile
 * motion, or call BBTC. It accepts a high-precision decimal altitude and
 * records the nearest representable float, double, and long double inputs
 * plus their immediate IEEE/libm nextafter neighbors.
 *
 * Exact hexadecimal representations are the normative captured altitude
 * values. The decimal fields are only convenient human-readable renderings.
 * Python reconstructs the EXACT binary altitude from the hexadecimal form,
 * avoiding decimal-printing errors when computing reference physics.
 *
 * This probe is a research-only companion to the independent A1 oracle.
 * It assumes only conforming C23 mathematical library behavior; it does not
 * assume long double is wider than double or has any particular byte format.
 *
 * Compile with an ordinary C compiler and -lm. Do not use fast-math flags.
 */
#include <errno.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/**
 * @brief Print native-family characteristics for the current compiler/ABI.
 *
 * This metadata is descriptive, not a promise of a particular IEEE encoding.
 * FLT_MANT_DIG and companions count radix-based significand digits. The
 * DECIMAL_DIG family indicates sufficient decimal digits for round trips.
 */
static void
print_precision_information(void)
{
    puts("family,radix,mantissa_digits,decimal_digits,min_exponent,max_exponent,storage_bytes");
    printf("float,%d,%d,%d,%d,%d,%zu\n", FLT_RADIX, FLT_MANT_DIG,
           FLT_DECIMAL_DIG, FLT_MIN_EXP, FLT_MAX_EXP, sizeof(float));
    printf("double,%d,%d,%d,%d,%d,%zu\n", FLT_RADIX, DBL_MANT_DIG,
           DBL_DECIMAL_DIG, DBL_MIN_EXP, DBL_MAX_EXP, sizeof(double));
    printf("long_double,%d,%d,%d,%d,%d,%zu\n", FLT_RADIX, LDBL_MANT_DIG,
           LDBL_DECIMAL_DIG, LDBL_MIN_EXP, LDBL_MAX_EXP, sizeof(long double));
}

/**
 * @brief Print one exact float value and its round-trip decimal rendering.
 * @param case_id Immutable, validated ASCII case identifier.
 * @param side One of below, at, or above.
 * @param altitude Native binary value, possibly just outside model domain.
 */
static void
print_float_sample(const char* case_id, const char* side, float altitude)
{
    printf("%s,float,%s,%.*g,%a\n", case_id, side, FLT_DECIMAL_DIG,
           (double)altitude, (double)altitude);
}

/** @brief Print one exact double value without precision demotion. */
static void
print_double_sample(const char* case_id, const char* side, double altitude)
{
    printf("%s,double,%s,%.*g,%a\n", case_id, side, DBL_DECIMAL_DIG,
           altitude, altitude);
}

/** @brief Print one exact long double value without precision demotion. */
static void
print_long_double_sample(const char* case_id, const char* side,
                         long double altitude)
{
    printf("%s,long_double,%s,%.*Lg,%La\n", case_id, side,
           LDBL_DECIMAL_DIG, altitude, altitude);
}

/**
 * @brief Validate an identifier intended for a simple CSV field.
 * @return Nonzero when the identifier is nonempty and contains only ASCII
 *         letters, digits, and underscore; otherwise zero.
 */
static int
valid_case_id(const char* case_id)
{
    if ((case_id == NULL) || (*case_id == '\0'))
    {
        return 0;
    }

    for (const unsigned char* p = (const unsigned char*)case_id;
         *p != '\0'; ++p)
    {
        const int letter = ((*p >= 'A') && (*p <= 'Z')) ||
                           ((*p >= 'a') && (*p <= 'z'));
        const int digit = (*p >= '0') && (*p <= '9');
        if (!letter && !digit && (*p != '_'))
        {
            return 0;
        }
    }
    return 1;
}

/**
 * @brief Accept one independent high-precision geometric altitude.
 *
 * Each strto* function independently rounds the same input decimal string to
 * its own native family. Calling a double parser and then casting would lose
 * long-double precision and undermine this experiment.
 *
 * The central value's two neighbors are generated using nextafterf,
 * nextafter, and nextafterl respectively. Endpoints legitimately produce
 * out-of-domain neighboring values: that is valuable negative-test evidence.
 *
 * @param argc Must be exactly three (program, identifier, decimal altitude).
 * @param argv ASCII identifier and finite decimal altitude.
 * @return EXIT_SUCCESS on valid processing; EXIT_FAILURE otherwise.
 */
int
main(int argc, char* argv[])
{
    if ((argc == 2) && (strcmp(argv[1], "--info") == 0))
    {
        print_precision_information();
        return EXIT_SUCCESS;
    }

    if ((argc != 3) || !valid_case_id(argv[1]))
    {
        fputs("Usage: native_precision_probe --info | case_id decimal_altitude\n", stderr);
        return EXIT_FAILURE;
    }

    const char* const case_id = argv[1];
    const char* const input = argv[2];
    char* end = NULL;

    errno = 0;
    const float altitude_f = strtof(input, &end);
    if ((errno != 0) || (end == input) || (*end != '\0') || !isfinite(altitude_f))
    {
        fputs("Invalid float-convertible finite altitude\n", stderr);
        return EXIT_FAILURE;
    }

    errno = 0;
    const double altitude_d = strtod(input, &end);
    if ((errno != 0) || (end == input) || (*end != '\0') || !isfinite(altitude_d))
    {
        fputs("Invalid double-convertible finite altitude\n", stderr);
        return EXIT_FAILURE;
    }

    errno = 0;
    const long double altitude_l = strtold(input, &end);
    if ((errno != 0) || (end == input) || (*end != '\0') || !isfinite(altitude_l))
    {
        fputs("Invalid long-double-convertible finite altitude\n", stderr);
        return EXIT_FAILURE;
    }

    puts("case_id,family,side,decimal_altitude_m,exact_hex_altitude_m");

    print_float_sample(case_id, "below", nextafterf(altitude_f, -INFINITY));
    print_float_sample(case_id, "at", altitude_f);
    print_float_sample(case_id, "above", nextafterf(altitude_f, INFINITY));

    print_double_sample(case_id, "below", nextafter(altitude_d, -INFINITY));
    print_double_sample(case_id, "at", altitude_d);
    print_double_sample(case_id, "above", nextafter(altitude_d, INFINITY));

    print_long_double_sample(case_id, "below", nextafterl(altitude_l, -INFINITY));
    print_long_double_sample(case_id, "at", altitude_l);
    print_long_double_sample(case_id, "above", nextafterl(altitude_l, INFINITY));

    return EXIT_SUCCESS;
}
