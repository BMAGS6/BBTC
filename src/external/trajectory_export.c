/**
 * @file trajectory_export.c
 * @brief Trajectory-1 text export implementation.
 *
 * Formatting only — no physics, no I/O, no allocation. Every chunk of
 * output passes through the caller's write callback.
 */

#include <bbtc/external_ballistics/trajectory_export.h>

#include <stdio.h>
#include <string.h>

#define CSV_HEADER_DOUBLE \
    "time_s,position_x_m,position_y_m,position_z_m," \
    "velocity_x_m_per_s,velocity_y_m_per_s,velocity_z_m_per_s," \
    "orientation_x,orientation_y,orientation_z,orientation_w," \
    "angular_velocity_x_rad_per_s,angular_velocity_y_rad_per_s," \
    "angular_velocity_z_rad_per_s," \
    "mach_number,drag_coefficient,dynamic_pressure_pa," \
    "applicability_flags\n"

#define TSV_HEADER_DOUBLE \
    "time_s\tposition_x_m\tposition_y_m\tposition_z_m\t" \
    "velocity_x_m_per_s\tvelocity_y_m_per_s\tvelocity_z_m_per_s\t" \
    "orientation_x\torientation_y\torientation_z\torientation_w\t" \
    "angular_velocity_x_rad_per_s\tangular_velocity_y_rad_per_s\t" \
    "angular_velocity_z_rad_per_s\t" \
    "mach_number\tdrag_coefficient\tdynamic_pressure_pa\t" \
    "applicability_flags\n"


/* ---- float family ---- */

bbtc_status_e
bbtc_eb_trajectory_export_float(
    const bbtc_eb_trajectory_sample_float_t* const samples,
    const size_t sample_count,
    const bbtc_eb_trajectory_export_format_e format,
    const bbtc_eb_trajectory_write_fn write_fn,
    void* const user_data)
{
    if (samples == NULL || write_fn == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    char buf[512];
    int n;

    switch (format)
    {
        case BBTC_EB_TRAJECTORY_EXPORT_CSV:
        case BBTC_EB_TRAJECTORY_EXPORT_TSV:
        {
            const char sep = format == BBTC_EB_TRAJECTORY_EXPORT_CSV
                           ? ',' : '\t';

            const char* hdr = format == BBTC_EB_TRAJECTORY_EXPORT_CSV
                            ? CSV_HEADER_DOUBLE : TSV_HEADER_DOUBLE;

            const size_t hdr_len = strlen(hdr);

            bbtc_status_e s = write_fn(user_data, hdr, hdr_len);

            if (s != BBTC_STATUS_SUCCESS)
                return s;

            for (size_t i = 0; i < sample_count; ++i)
            {
                const bbtc_eb_trajectory_sample_float_t* p = &samples[i];

                n = snprintf(buf, sizeof(buf),
                    "%.9g%c%.9g%c%.9g%c%.9g%c"
                    "%.9g%c%.9g%c%.9g%c"
                    "%.9g%c%.9g%c%.9g%c%.9g%c"
                    "%.9g%c%.9g%c%.9g%c"
                    "%.9g%c%.9g%c%.9g%c%llu\n",
                    (double)p->time_s, sep,
                    (double)p->position_m.x, sep,
                    (double)p->position_m.y, sep,
                    (double)p->position_m.z, sep,
                    (double)p->velocity_m_per_s.x, sep,
                    (double)p->velocity_m_per_s.y, sep,
                    (double)p->velocity_m_per_s.z, sep,
                    (double)p->orientation_world_from_body.x, sep,
                    (double)p->orientation_world_from_body.y, sep,
                    (double)p->orientation_world_from_body.z, sep,
                    (double)p->orientation_world_from_body.w, sep,
                    (double)p->angular_velocity_body_rad_per_s.x, sep,
                    (double)p->angular_velocity_body_rad_per_s.y, sep,
                    (double)p->angular_velocity_body_rad_per_s.z, sep,
                    (double)p->mach_number, sep,
                    (double)p->drag_coefficient, sep,
                    (double)p->dynamic_pressure_pa, sep,
                    (unsigned long long)p->applicability_flags);

                if (n < 0 || (size_t)n >= sizeof(buf))
                    return BBTC_STATUS_NUMERICAL_FAILURE;

                s = write_fn(user_data, buf, (size_t)n);

                if (s != BBTC_STATUS_SUCCESS)
                    return s;
            }
            return BBTC_STATUS_SUCCESS;
        }

        case BBTC_EB_TRAJECTORY_EXPORT_JSON:
        {
            bbtc_status_e s = write_fn(user_data, "[\n", 2);

            if (s != BBTC_STATUS_SUCCESS)
                return s;

            for (size_t i = 0; i < sample_count; ++i)
            {
                const bbtc_eb_trajectory_sample_float_t* p = &samples[i];

                n = snprintf(buf, sizeof(buf),
                    "%s  {\"time_s\": %.9g, "
                    "\"position_m\": [%.9g, %.9g, %.9g], "
                    "\"velocity_m_per_s\": [%.9g, %.9g, %.9g], "
                    "\"orientation_xyzw\": [%.9g, %.9g, %.9g, %.9g], "
                    "\"angular_velocity_rad_per_s\": [%.9g, %.9g, %.9g], "
                    "\"mach_number\": %.9g, "
                    "\"drag_coefficient\": %.9g, "
                    "\"dynamic_pressure_pa\": %.9g, "
                    "\"applicability_flags\": %llu}%s\n",
                    i == 0 ? "" : ",",
                    (double)p->time_s,
                    (double)p->position_m.x, (double)p->position_m.y,
                    (double)p->position_m.z,
                    (double)p->velocity_m_per_s.x,
                    (double)p->velocity_m_per_s.y,
                    (double)p->velocity_m_per_s.z,
                    (double)p->orientation_world_from_body.x,
                    (double)p->orientation_world_from_body.y,
                    (double)p->orientation_world_from_body.z,
                    (double)p->orientation_world_from_body.w,
                    (double)p->angular_velocity_body_rad_per_s.x,
                    (double)p->angular_velocity_body_rad_per_s.y,
                    (double)p->angular_velocity_body_rad_per_s.z,
                    (double)p->mach_number,
                    (double)p->drag_coefficient,
                    (double)p->dynamic_pressure_pa,
                    (unsigned long long)p->applicability_flags,
                    i + 1 == sample_count ? "" : ",");

                if (n < 0 || (size_t)n >= sizeof(buf))
                    return BBTC_STATUS_NUMERICAL_FAILURE;

                s = write_fn(user_data, buf, (size_t)n);

                if (s != BBTC_STATUS_SUCCESS)
                    return s;
            }
            return write_fn(user_data, "]\n", 2);
        }
    }

    return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;
}


/* ---- double family ---- */

bbtc_status_e
bbtc_eb_trajectory_export_double(
    const bbtc_eb_trajectory_sample_double_t* const samples,
    const size_t sample_count,
    const bbtc_eb_trajectory_export_format_e format,
    const bbtc_eb_trajectory_write_fn write_fn,
    void* const user_data)
{
    if (samples == NULL || write_fn == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    char buf[768];
    int n;

    switch (format)
    {
        case BBTC_EB_TRAJECTORY_EXPORT_CSV:
        case BBTC_EB_TRAJECTORY_EXPORT_TSV:
        {
            const char sep = format == BBTC_EB_TRAJECTORY_EXPORT_CSV
                           ? ',' : '\t';

            const char* hdr = format == BBTC_EB_TRAJECTORY_EXPORT_CSV
                            ? CSV_HEADER_DOUBLE : TSV_HEADER_DOUBLE;

            bbtc_status_e s = write_fn(user_data, hdr, strlen(hdr));

            if (s != BBTC_STATUS_SUCCESS)
                return s;

            for (size_t i = 0; i < sample_count; ++i)
            {
                const bbtc_eb_trajectory_sample_double_t* p = &samples[i];

                n = snprintf(buf, sizeof(buf),
                    "%.17g%c%.17g%c%.17g%c%.17g%c"
                    "%.17g%c%.17g%c%.17g%c"
                    "%.17g%c%.17g%c%.17g%c%.17g%c"
                    "%.17g%c%.17g%c%.17g%c"
                    "%.17g%c%.17g%c%.17g%c%llu\n",
                    p->time_s, sep,
                    p->position_m.x, sep,
                    p->position_m.y, sep,
                    p->position_m.z, sep,
                    p->velocity_m_per_s.x, sep,
                    p->velocity_m_per_s.y, sep,
                    p->velocity_m_per_s.z, sep,
                    p->orientation_world_from_body.x, sep,
                    p->orientation_world_from_body.y, sep,
                    p->orientation_world_from_body.z, sep,
                    p->orientation_world_from_body.w, sep,
                    p->angular_velocity_body_rad_per_s.x, sep,
                    p->angular_velocity_body_rad_per_s.y, sep,
                    p->angular_velocity_body_rad_per_s.z, sep,
                    p->mach_number, sep,
                    p->drag_coefficient, sep,
                    p->dynamic_pressure_pa, sep,
                    (unsigned long long)p->applicability_flags);

                if (n < 0 || (size_t)n >= sizeof(buf))
                    return BBTC_STATUS_NUMERICAL_FAILURE;

                s = write_fn(user_data, buf, (size_t)n);

                if (s != BBTC_STATUS_SUCCESS)
                    return s;
            }
            return BBTC_STATUS_SUCCESS;
        }

        case BBTC_EB_TRAJECTORY_EXPORT_JSON:
        {
            bbtc_status_e s = write_fn(user_data, "[\n", 2);

            if (s != BBTC_STATUS_SUCCESS)
                return s;

            for (size_t i = 0; i < sample_count; ++i)
            {
                const bbtc_eb_trajectory_sample_double_t* p = &samples[i];

                n = snprintf(buf, sizeof(buf),
                    "%s  {\"time_s\": %.17g, "
                    "\"position_m\": [%.17g, %.17g, %.17g], "
                    "\"velocity_m_per_s\": [%.17g, %.17g, %.17g], "
                    "\"orientation_xyzw\": [%.17g, %.17g, %.17g, %.17g], "
                    "\"angular_velocity_rad_per_s\": [%.17g, %.17g, %.17g], "
                    "\"mach_number\": %.17g, "
                    "\"drag_coefficient\": %.17g, "
                    "\"dynamic_pressure_pa\": %.17g, "
                    "\"applicability_flags\": %llu}%s\n",
                    i == 0 ? "" : ",",
                    p->time_s,
                    p->position_m.x, p->position_m.y, p->position_m.z,
                    p->velocity_m_per_s.x, p->velocity_m_per_s.y,
                    p->velocity_m_per_s.z,
                    p->orientation_world_from_body.x,
                    p->orientation_world_from_body.y,
                    p->orientation_world_from_body.z,
                    p->orientation_world_from_body.w,
                    p->angular_velocity_body_rad_per_s.x,
                    p->angular_velocity_body_rad_per_s.y,
                    p->angular_velocity_body_rad_per_s.z,
                    p->mach_number,
                    p->drag_coefficient,
                    p->dynamic_pressure_pa,
                    (unsigned long long)p->applicability_flags,
                    i + 1 == sample_count ? "" : ",");

                if (n < 0 || (size_t)n >= sizeof(buf))
                    return BBTC_STATUS_NUMERICAL_FAILURE;

                s = write_fn(user_data, buf, (size_t)n);

                if (s != BBTC_STATUS_SUCCESS)
                    return s;
            }
            return write_fn(user_data, "]\n", 2);
        }
    }

    return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;
}


/* ---- long-double family ---- */

bbtc_status_e
bbtc_eb_trajectory_export_long_double(
    const bbtc_eb_trajectory_sample_long_double_t* const samples,
    const size_t sample_count,
    const bbtc_eb_trajectory_export_format_e format,
    const bbtc_eb_trajectory_write_fn write_fn,
    void* const user_data)
{
    if (samples == NULL || write_fn == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    char buf[1024];
    int n;

    switch (format)
    {
        case BBTC_EB_TRAJECTORY_EXPORT_CSV:
        case BBTC_EB_TRAJECTORY_EXPORT_TSV:
        {
            const char sep = format == BBTC_EB_TRAJECTORY_EXPORT_CSV
                           ? ',' : '\t';

            const char* hdr = format == BBTC_EB_TRAJECTORY_EXPORT_CSV
                            ? CSV_HEADER_DOUBLE : TSV_HEADER_DOUBLE;

            bbtc_status_e s = write_fn(user_data, hdr, strlen(hdr));

            if (s != BBTC_STATUS_SUCCESS)
                return s;

            for (size_t i = 0; i < sample_count; ++i)
            {
                const bbtc_eb_trajectory_sample_long_double_t* p = &samples[i];

                n = snprintf(buf, sizeof(buf),
                    "%.21Lg%c%.21Lg%c%.21Lg%c%.21Lg%c"
                    "%.21Lg%c%.21Lg%c%.21Lg%c"
                    "%.21Lg%c%.21Lg%c%.21Lg%c%.21Lg%c"
                    "%.21Lg%c%.21Lg%c%.21Lg%c"
                    "%.21Lg%c%.21Lg%c%.21Lg%c%llu\n",
                    p->time_s, sep,
                    p->position_m.x, sep,
                    p->position_m.y, sep,
                    p->position_m.z, sep,
                    p->velocity_m_per_s.x, sep,
                    p->velocity_m_per_s.y, sep,
                    p->velocity_m_per_s.z, sep,
                    p->orientation_world_from_body.x, sep,
                    p->orientation_world_from_body.y, sep,
                    p->orientation_world_from_body.z, sep,
                    p->orientation_world_from_body.w, sep,
                    p->angular_velocity_body_rad_per_s.x, sep,
                    p->angular_velocity_body_rad_per_s.y, sep,
                    p->angular_velocity_body_rad_per_s.z, sep,
                    p->mach_number, sep,
                    p->drag_coefficient, sep,
                    p->dynamic_pressure_pa, sep,
                    (unsigned long long)p->applicability_flags);

                if (n < 0 || (size_t)n >= sizeof(buf))
                    return BBTC_STATUS_NUMERICAL_FAILURE;

                s = write_fn(user_data, buf, (size_t)n);

                if (s != BBTC_STATUS_SUCCESS)
                    return s;
            }
            return BBTC_STATUS_SUCCESS;
        }
        case BBTC_EB_TRAJECTORY_EXPORT_JSON:
        {
            bbtc_status_e s = write_fn(user_data, "[\n", 2);
            if (s != BBTC_STATUS_SUCCESS)
                return s;

            for (size_t i = 0; i < sample_count; ++i)
            {
                const bbtc_eb_trajectory_sample_long_double_t* p = &samples[i];

                n = snprintf(buf, sizeof(buf),
                    "%s  {\"time_s\": %.21Lg, "
                    "\"position_m\": [%.21Lg, %.21Lg, %.21Lg], "
                    "\"velocity_m_per_s\": [%.21Lg, %.21Lg, %.21Lg], "
                    "\"orientation_xyzw\": [%.21Lg, %.21Lg, %.21Lg, %.21Lg], "
                    "\"angular_velocity_rad_per_s\": [%.21Lg, %.21Lg, %.21Lg], "
                    "\"mach_number\": %.21Lg, "
                    "\"drag_coefficient\": %.21Lg, "
                    "\"dynamic_pressure_pa\": %.21Lg, "
                    "\"applicability_flags\": %llu}%s\n",
                    i == 0 ? "" : ",",
                    p->time_s,
                    p->position_m.x, p->position_m.y, p->position_m.z,
                    p->velocity_m_per_s.x, p->velocity_m_per_s.y,
                    p->velocity_m_per_s.z,
                    p->orientation_world_from_body.x,
                    p->orientation_world_from_body.y,
                    p->orientation_world_from_body.z,
                    p->orientation_world_from_body.w,
                    p->angular_velocity_body_rad_per_s.x,
                    p->angular_velocity_body_rad_per_s.y,
                    p->angular_velocity_body_rad_per_s.z,
                    p->mach_number,
                    p->drag_coefficient,
                    p->dynamic_pressure_pa,
                    (unsigned long long)p->applicability_flags,
                    i + 1 == sample_count ? "" : ",");


                if (n < 0 || (size_t)n >= sizeof(buf))
                    return BBTC_STATUS_NUMERICAL_FAILURE;

                s = write_fn(user_data, buf, (size_t)n);

                if (s != BBTC_STATUS_SUCCESS)
                    return s;
            }
            return write_fn(user_data, "]\n", 2);
        }
    }

    return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;
}
