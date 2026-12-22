/**
 * @file
 * @brief Exact-native text bridge to the new BBTC A1 production candidate.
 *
 * Each request is "family TAB hexadecimal_altitude NEWLINE". One response is
 * "status TAB parsed_altitude TAB temperature TAB pressure TAB density TAB
 * sound NEWLINE". The runner verifies the parsed input against its exact
 * rational value before comparing any thermodynamic outputs.
 * Input and output hexadecimal strings preserve the native x87 precision.
 */
#include <bbtc/external_ballistics/ussa76_a1.h>

#include <fenv.h>
#include <float.h>
#include <locale.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int evaluate_float(const char* input, const bbtc_eb_ussa76_a1_float_t* context)
{
    char* end = NULL;
    const float altitude = strtof(input, &end);
    if (end == input || *end != '\0' || !isfinite(altitude))
        return 1;

    bbtc_eb_atmosphere_sample_float_t sample = {0};
    const bbtc_status_e status = bbtc_eb_ussa76_a1_evaluate_float(
        context, altitude, &sample
    );
    printf("%u\t%a\t%a\t%a\t%a\t%a\n", (unsigned)status, (double)altitude,
           (double)sample.temperature_k, (double)sample.absolute_pressure_pa,
           (double)sample.air_density_kg_per_m3, (double)sample.speed_of_sound_m_per_s);
    return 0;
}

static int evaluate_double(const char* input, const bbtc_eb_ussa76_a1_double_t* context)
{
    char* end = NULL;
    const double altitude = strtod(input, &end);
    if (end == input || *end != '\0' || !isfinite(altitude))
        return 1;

    bbtc_eb_atmosphere_sample_double_t sample = {0};
    const bbtc_status_e status = bbtc_eb_ussa76_a1_evaluate_double(
        context, altitude, &sample
    );
    printf("%u\t%a\t%a\t%a\t%a\t%a\n", (unsigned)status, altitude,
           sample.temperature_k, sample.absolute_pressure_pa,
           sample.air_density_kg_per_m3, sample.speed_of_sound_m_per_s);
    return 0;
}

static int evaluate_long_double(const char* input,
                                const bbtc_eb_ussa76_a1_long_double_t* context)
{
    char* end = NULL;
    const long double altitude = strtold(input, &end);
    if (end == input || *end != '\0' || !isfinite(altitude))
        return 1;

    bbtc_eb_atmosphere_sample_long_double_t sample = {0};
    const bbtc_status_e status = bbtc_eb_ussa76_a1_evaluate_long_double(
        context, altitude, &sample
    );
    printf("%u\t%La\t%La\t%La\t%La\t%La\n", (unsigned)status, altitude,
           sample.temperature_k, sample.absolute_pressure_pa,
           sample.air_density_kg_per_m3, sample.speed_of_sound_m_per_s);
    return 0;
}

int main(int argc, char** argv)
{
    if (setlocale(LC_NUMERIC, "C") == NULL || fegetround() != FE_TONEAREST)
        return EXIT_FAILURE;

    if (argc == 2 && strcmp(argv[1], "--profile") == 0)
    {
        printf("PROFILE,%d,%d,%d,%d,%zu,%zu,%zu\n", FLT_RADIX,
               FLT_MANT_DIG, DBL_MANT_DIG, LDBL_MANT_DIG,
               sizeof(float), sizeof(double), sizeof(long double));
        return EXIT_SUCCESS;
    }
    if (argc != 1)
        return EXIT_FAILURE;

    bbtc_eb_ussa76_a1_float_t context_float = {0};
    bbtc_eb_ussa76_a1_double_t context_double = {0};
    bbtc_eb_ussa76_a1_long_double_t context_long_double = {0};
    if (bbtc_eb_ussa76_a1_init_float(&context_float) != BBTC_STATUS_SUCCESS
        || bbtc_eb_ussa76_a1_init_double(&context_double) != BBTC_STATUS_SUCCESS
        || bbtc_eb_ussa76_a1_init_long_double(&context_long_double) != BBTC_STATUS_SUCCESS)
    {
        fputs("A1 context initialization failed\n", stderr);
        return EXIT_FAILURE;
    }

    char line[256];
    while (fgets(line, sizeof(line), stdin) != NULL)
    {
        char* newline = strchr(line, '\n');
        char* tab = strchr(line, '\t');
        if (newline == NULL || tab == NULL || tab >= newline)
            return EXIT_FAILURE;

        *newline = '\0';
        *tab = '\0';
        const char* input = tab + 1;
        int error;
        if (strcmp(line, "float") == 0)
            error = evaluate_float(input, &context_float);
        else if (strcmp(line, "double") == 0)
            error = evaluate_double(input, &context_double);
        else if (strcmp(line, "long_double") == 0)
            error = evaluate_long_double(input, &context_long_double);
        else
            return EXIT_FAILURE;
        if (error != 0 || ferror(stdout))
            return EXIT_FAILURE;
    }
    return ferror(stdin) ? EXIT_FAILURE : EXIT_SUCCESS;
}
