/**
 * @file
 * @brief Drag-1b2 native-scalar measurement bridge for the Fraction oracle.
 *
 * This executable is a TEST TOOL, not a production API. It parses finite
 * hexadecimal floating-point inputs independently for each C precision family,
 * invokes the real linked BBTC evaluator, and prints the actual rounded inputs
 * and outputs in a lossless hexadecimal representation.
 *
 * Protocol (ASCII, C locale):
 *   Request:  f|d|l x0 y0 x1 y1 x
 *   Reply:    R family status x0 y0 x1 y1 x result
 *   Metadata: M family radix mantissa_bits min_exp max_exp
 *
 * All data are caller-supplied synthetic numbers. No ballistic reference
 * tables, ballistic coefficients, or physical drag laws are used here.
 *
 * IMPORTANT: long double remains long double from strtold to %La. The
 * standard output representation is exact for the native binary format; it
 * is NOT converted to double or rounded to a decimal display precision.
 *
 * The input process uses a single pair of nodes. This isolates the numerical
 * interpolation from table selection. Structural/table-contract testing is
 * already performed in the separately maintained Drag-1b1 C suite.
 */
#include <bbtc/numerics/linear_table.h>

#include <float.h>
#include <locale.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/** @brief Test-protocol maximum length of a single numeric token. */
enum { BBTC_ORACLE_TOKEN_SIZE = 128 };

/**
 * @brief Parse all six request fields; reject partial numeric conversions.
 *
 * The token `MAX` represents that family's largest finite positive value;
 * `-MAX` its negative. Named tokens provide wide-range tests without relying
 * on platform-specific literal spellings or double-range conversions.
 */
#define DEFINE_ORACLE_HANDLER(SUFFIX, LETTER, TYPE, NODE, STRTO, MAXIMUM, FORMAT) \
    static int handle_##SUFFIX(const char* a, const char* b,                  \
                               const char* c, const char* d,                 \
                               const char* e)                                \
    {                                                                         \
        const char* text_values[] = {a, b, c, d, e};                          \
        TYPE values[5];                                                       \
        for (int i = 0; i < 5; ++i)                                           \
        {                                                                     \
            if (strcmp(text_values[i], "MAX") == 0)                            \
                values[i] = (MAXIMUM);                                        \
            else if (strcmp(text_values[i], "-MAX") == 0)                      \
                values[i] = -(MAXIMUM);                                       \
            else                                                              \
            {                                                                 \
                char* tail = NULL;                                            \
                values[i] = STRTO(text_values[i], &tail);                     \
                if (tail == text_values[i] || *tail != '\0')                   \
                    return 0;                                                 \
            }                                                                 \
            if (!isfinite(values[i]))                                         \
                return 0;                                                     \
        }                                                                     \
        const NODE nodes[2] = {{values[0], values[1]},                       \
                               {values[2], values[3]}};                      \
        TYPE y = (TYPE)0;                                                     \
        const bbtc_status_e status =                                          \
            bbtc_numeric_linear_table_evaluate_##SUFFIX(                     \
                nodes, 2, values[4], &y);                                     \
        /* The same format in all six positions preserves exact values. */   \
        printf("R " LETTER " %u " FORMAT " " FORMAT " " FORMAT " " FORMAT     \
               " " FORMAT " " FORMAT "\n",                                 \
               (unsigned)status,                                              \
               values[0], values[1], values[2], values[3], values[4], y);     \
        return 1;                                                             \
    }

DEFINE_ORACLE_HANDLER(float, "f", float, bbtc_numeric_linear_node_float_t,
                      strtof, FLT_MAX, "%a")
DEFINE_ORACLE_HANDLER(double, "d", double, bbtc_numeric_linear_node_double_t,
                      strtod, DBL_MAX, "%a")
DEFINE_ORACLE_HANDLER(long_double, "l", long double,
                      bbtc_numeric_linear_node_long_double_t,
                      strtold, LDBL_MAX, "%La")
#undef DEFINE_ORACLE_HANDLER

/**
 * @brief Process a deterministic stream of test cases.
 *
 * The driver emits platform metadata once, then exactly one reply per valid
 * request. It exits with failure on malformed requests, unexpected token
 * lengths, or a truncated line, so no test can silently disappear.
 */
int main(void)
{
    if (setlocale(LC_NUMERIC, "C") == NULL)
        return EXIT_FAILURE;

    printf("M f %d %d %d %d\n", FLT_RADIX, FLT_MANT_DIG,
           FLT_MIN_EXP, FLT_MAX_EXP);
    printf("M d %d %d %d %d\n", FLT_RADIX, DBL_MANT_DIG,
           DBL_MIN_EXP, DBL_MAX_EXP);
    printf("M l %d %d %d %d\n", FLT_RADIX, LDBL_MANT_DIG,
           LDBL_MIN_EXP, LDBL_MAX_EXP);

    char line[1024];
    while (fgets(line, sizeof(line), stdin) != NULL)
    {
        if (strchr(line, '\n') == NULL && !feof(stdin))
            return EXIT_FAILURE;
        char family[8];
        char tok[5][BBTC_ORACLE_TOKEN_SIZE];
        char surplus[2];
        const int scanned = sscanf(line,
            "%7s %127s %127s %127s %127s %127s %1s",
            family, tok[0], tok[1], tok[2], tok[3], tok[4], surplus);
        if (scanned != 6)
            return EXIT_FAILURE;
        int success = 0;
        if (strcmp(family, "f") == 0)
            success = handle_float(tok[0], tok[1], tok[2], tok[3], tok[4]);
        else if (strcmp(family, "d") == 0)
            success = handle_double(tok[0], tok[1], tok[2], tok[3], tok[4]);
        else if (strcmp(family, "l") == 0)
            success = handle_long_double(tok[0], tok[1], tok[2], tok[3], tok[4]);
        if (!success)
            return EXIT_FAILURE;
    }
    return ferror(stdin) ? EXIT_FAILURE : EXIT_SUCCESS;
}
