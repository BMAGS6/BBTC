/**
 * @file test_eb_trajectory_export.c
 * @brief Trajectory-1 export tests.
 */
#include <bbtc/external_ballistics/trajectory_export.h>

#include <stdio.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>

#define REQUIRE(EXPR)                                                       \
    do                                                                      \
    {                                                                       \
        if (!(EXPR))                                                        \
        {                                                                   \
            fprintf(stderr, "%s:%d: %s failed\n",                           \
                    __FILE__, __LINE__, #EXPR);                             \
            return 0;                                                       \
        }                                                                   \
    } while (0)

typedef struct
{
    char   buffer[8192];
    size_t length;
}
collect_t;

static bbtc_status_e collect_write(
    void* user_data, const char* data, size_t length)
{
    collect_t* c = (collect_t*)user_data;

    if (c->length + length > sizeof(c->buffer))
        return BBTC_STATUS_OUTSIDE_DOMAIN;

    memcpy(c->buffer + c->length, data, length);
    c->length += length;
    c->buffer[c->length] = '\0';

    return BBTC_STATUS_SUCCESS;
}


static bbtc_eb_trajectory_sample_double_t make_sample(double t)
{
    bbtc_eb_trajectory_sample_double_t s = {0};

    s.time_s                      = t;
    s.position_m                  = (bbtc_eb_vec3_double_t){ t * 100.0, 0.0, 100.0 - t };
    s.velocity_m_per_s            = (bbtc_eb_vec3_double_t){ 100.0, 0.0, -1.0 };
    s.orientation_world_from_body = (bbtc_eb_quat_double_t){ 0.0, 0.0, 0.0, 1.0 };
    s.mach_number                 = 0.5;
    s.drag_coefficient            = 0.25;
    s.dynamic_pressure_pa         = 50000.0;
    s.applicability_flags         = 0;

    return s;
}


static int test_csv_format(void)
{
    bbtc_eb_trajectory_sample_double_t samples[2] =
    {
        make_sample(0.0),
        make_sample(0.1)
    };
    collect_t col = {0};

    REQUIRE(bbtc_eb_trajectory_export_double(
        samples, 2, BBTC_EB_TRAJECTORY_EXPORT_CSV, &collect_write, &col)
        == BBTC_STATUS_SUCCESS);
    REQUIRE(col.length > 0);
    REQUIRE(strstr(col.buffer, "time_s,position_x_m,") != NULL);
    REQUIRE(strstr(col.buffer, "0,") != NULL);

    return 1;
}


static int test_tsv_format(void)
{
    bbtc_eb_trajectory_sample_double_t samples[1] = { make_sample(0.0) };

    collect_t col = {0};

    REQUIRE(bbtc_eb_trajectory_export_double(
        samples, 1, BBTC_EB_TRAJECTORY_EXPORT_TSV, &collect_write, &col)
        == BBTC_STATUS_SUCCESS);

    REQUIRE(strstr(col.buffer, "time_s\tposition_x_m") != NULL);

    return 1;
}


static int test_json_format(void)
{
    bbtc_eb_trajectory_sample_double_t samples[2] =
    {
        make_sample(0.0), make_sample(0.1)
    };
    collect_t col = {0};

    REQUIRE(bbtc_eb_trajectory_export_double(
        samples, 2, BBTC_EB_TRAJECTORY_EXPORT_JSON, &collect_write, &col)
        == BBTC_STATUS_SUCCESS);

    REQUIRE(col.buffer[0] == '[');
    REQUIRE(strstr(col.buffer, "\"time_s\": 0") != NULL);
    REQUIRE(strstr(col.buffer, "\"orientation_xyzw\"") != NULL);

    return 1;
}


static int test_null_args(void)
{
    bbtc_eb_trajectory_sample_double_t samples[1] = { make_sample(0.0) };
    collect_t col = {0};

    REQUIRE(bbtc_eb_trajectory_export_double(
        NULL, 1, BBTC_EB_TRAJECTORY_EXPORT_CSV, &collect_write, &col)
        == BBTC_STATUS_INVALID_ARGUMENT);

    REQUIRE(bbtc_eb_trajectory_export_double(
        samples, 1, BBTC_EB_TRAJECTORY_EXPORT_CSV, NULL, &col)
        == BBTC_STATUS_INVALID_ARGUMENT);

    return 1;
}


static int test_zero_samples(void)
{
    bbtc_eb_trajectory_sample_double_t samples[1] = { make_sample(0.0) };
    collect_t col = {0};

    /* Zero samples still writes header (CSV) or empty array (JSON). */
    REQUIRE(bbtc_eb_trajectory_export_double(
        samples, 0, BBTC_EB_TRAJECTORY_EXPORT_CSV, &collect_write, &col)
        == BBTC_STATUS_SUCCESS);

    REQUIRE(col.length > 0);

    return 1;
}


int main(void)
{
    if (!test_csv_format())   return EXIT_FAILURE;
    if (!test_tsv_format())   return EXIT_FAILURE;
    if (!test_json_format())  return EXIT_FAILURE;
    if (!test_null_args())    return EXIT_FAILURE;
    if (!test_zero_samples()) return EXIT_FAILURE;

    return EXIT_SUCCESS;
}
