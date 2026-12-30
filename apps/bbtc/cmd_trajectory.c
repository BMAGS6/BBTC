/**
 * @file main.c
 * @brief bbtc trajectory subcommand implementation.
 *
 * Parses the trajectory option set, builds a bbtc_eb_trajectory_input_double_t
 * record, calls bbtc_eb_trajectory_run_double, and writes samples and a
 * summary. No physics or trajectory logic lives here — every computation
 * delegates to the library.
 */

#include "cmd_trajectory.h"
#include "color.h"
#include "common.h"

#include <bbtc/external_ballistics/reference_drag_catalog.h>
#include <bbtc/external_ballistics/reference_drag_provider.h>
#include <bbtc/external_ballistics/trajectory.h>
#include <bbtc/external_ballistics/trajectory_export.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#if defined(__STDC_VERSION__) && __STDC_VERSION__ < 202311L
#   include <stdbool.h>
#endif


/*
 * One pound per square inch expressed in kilograms per square metre:
 *   0.45359237 kg / (0.0254 m)^2 = 703.069579639... kg/m^2
 * Used for the default lb/in^2 BC -> kg/m^2 conversion.
 */
#define BBTC_LB_PER_IN2_TO_KG_PER_M2 703.069579639

/* One inch in metres. */
#define BBTC_INCH_TO_M 0.0254

/* One grain in kilograms. */
#define BBTC_GRAIN_TO_KG 6.479891e-5


static const char* const k_help_text =
    "Usage: bbtc trajectory [options]\n"
    "\n"
    "Run a ballistic trajectory simulation.\n"
    "\n"
    "Required options:\n"
    "  --model NAME             Reference drag model (G1, G2, G5, G6, G7, G8,\n"
    "                           GI, GS, RA4; GL is rejected)\n"
    "  --mass KG                Projectile mass in kilograms\n"
    "  --mass-gr GR             Projectile mass in grains (1 gr = 6.47989e-5 kg)\n"
    "  --diameter M             Projectile diameter in metres\n"
    "  --diameter-in IN         Projectile diameter in inches (1 in = 0.0254 m)\n"
    "  --mv M_PER_S             Muzzle velocity in metres per second\n"
    "  --bc VALUE               Ballistic coefficient (default unit lb/in^2)\n"
    "  --bc-unit UNIT           BC unit: lb-in2 or kg-m2 (default lb-in2)\n"
    "  --form-factor VALUE      Dimensionless form factor i (alt. to --bc)\n"
    "\n"
    "Launch and geometry:\n"
    "  --elevation-deg DEG      Launch elevation in degrees (default 0)\n"
    "  --elevation-rad RAD      Launch elevation in radians\n"
    "  --azimuth-deg DEG        Launch azimuth in degrees (default 0)\n"
    "  --azimuth-rad RAD        Launch azimuth in radians\n"
    "  --origin-x M             Launch X position (default 0)\n"
    "  --origin-y M             Launch Y position (default 0)\n"
    "  --origin-z M             Launch Z position (default 0)\n"
    "  --ground-z M             Ground plane Z (default 0)\n"
    "\n"
    "Simulation:\n"
    "  --max-time S             Max simulated time in seconds (default 30)\n"
    "  --max-distance M         Max horizontal distance in metres (default 100000)\n"
    "  --sample-interval S      Time between samples in seconds (default 0.05)\n"
    "\n"
    "Atmosphere (defaults to standard sea level):\n"
    "  --atmosphere MODE        std or vacuum (default std)\n"
    "  --temperature K          Temperature in kelvin (default 288.15)\n"
    "  --pressure PA            Pressure in pascals (default 101325)\n"
    "  --density KG_PER_M3      Air density in kg/m^3 (default 1.225)\n"
    "  --sound-speed M_PER_S    Sound speed in m/s (default 340)\n"
    "  --gravity M_PER_S2       Gravity acceleration (default -9.80665)\n"
    "\n"
    "Output:\n"
    "  --format FMT             Sample format: csv, tsv, json (default csv)\n"
    "  --output FILE            Write samples to FILE instead of stdout\n"
    "  --summary                Show summary on stderr even without --output\n"
    "  --quiet                  Suppress summary output\n"
    "  --color MODE             Color: auto, always, never (default auto)\n"
    "  --help, -h               Show this help text\n"
    "\n"
    "Exit codes:\n"
    "  0  success\n"
    "  1  usage error (bad command-line arguments)\n"
    "  2  runtime error (validation or library failure)\n"
    "  3  I/O error (could not open or write output file)\n";


typedef enum
{
    ATMOSPHERE_STD = 0,
    ATMOSPHERE_VACUUM = 1
}
atmosphere_mode_e;

typedef enum
{
    FORMAT_CSV  = 0,
    FORMAT_TSV  = 1,
    FORMAT_JSON = 2
}
output_format_e;

typedef enum
{
    BC_UNIT_LB_IN2 = 0,
    BC_UNIT_KG_M2  = 1
}
bc_unit_e;

typedef enum
{
    COLOR_AUTO   = 0,
    COLOR_ALWAYS = 1,
    COLOR_NEVER  = 2
}
color_mode_e;


typedef struct
{
    bool has_model;
    bbtc_eb_reference_drag_model_e model;

    bool has_form_factor;
    double form_factor;

    bool has_bc;
    double bc_value;
    bc_unit_e bc_unit;

    bool has_mass;
    double mass_kg;

    bool has_diameter;
    double diameter_m;

    bool has_mv;
    double muzzle_velocity_m_per_s;

    double elevation_rad;
    double azimuth_rad;

    double origin_x;
    double origin_y;
    double origin_z;
    double ground_z;

    double max_time_s;
    double max_distance_m;
    double sample_interval_s;

    atmosphere_mode_e atmosphere;
    double temperature_k;
    double pressure_pa;
    double density_kg_m3;
    double sound_speed_m_per_s;

    double gravity_m_s2;

    output_format_e format;
    const char* output_path;
    bool summary_forced;
    bool quiet;

    color_mode_e color_mode;
}
trajectory_opts_t;


static void opts_defaults(trajectory_opts_t* const o)
{
    memset(o, 0, sizeof(*o));
    o->bc_unit             = BC_UNIT_LB_IN2;
    o->max_time_s          =     30.0;
    o->max_distance_m      = 100000.0;
    o->sample_interval_s   =      0.05;
    o->atmosphere          = ATMOSPHERE_STD;
    o->temperature_k       =    288.15;
    o->pressure_pa         = 101325.0;
    o->density_kg_m3       =      1.225;
    o->sound_speed_m_per_s =    340.0;
    o->gravity_m_s2        =     -9.80665;
    o->format              = FORMAT_CSV;
    o->output_path         = NULL;
    o->summary_forced      = false;
    o->quiet               = false;
    o->color_mode          = COLOR_AUTO;
}


static bool parse_double_into(const char* const s, double* const out,
                              const char* const opt_name)
{
    if (!bbtc_cli_parse_double(s, out))
    {
        bbtc_cli_error("--%s: invalid number '%s'", opt_name, s);
        return false;
    }
    return true;
}


/**
 * @brief Parse the option set. Returns 0 on success, 1 on usage error.
 *
 * Recognizes --help anywhere and returns a special signal (-1) so the
 * caller knows to print help and exit 0.
 */
static int parse_opts(const int argc, char* const argv[],trajectory_opts_t* const opts)
{
    /*
     * Check for --help first, so `bbtc trajectory --help --anything` shows
     * help instead of erroring on the unknown option.
     */
    for (int k = 0; k < argc; ++k)
    {
        if (strcmp(argv[k], "--help") == 0 || strcmp(argv[k], "-h") == 0)
            return -1;
    }

    int i = 0;
    while (i < argc)
    {
        char key[128];
        const char* value = NULL;
        const int rc = bbtc_cli_next_opt(argc, argv, &i,
                                         key, sizeof(key), &value);

        if (rc == 0)
        {
            bbtc_cli_error("unexpected argument '%s'", argv[i]);
            return 1;
        }
        if (rc < 0)
        {
            bbtc_cli_error("malformed option '%s'", argv[i]);
            return 1;
        }

        /* ---- Required options ---- */
        if (strcmp(key, "model") == 0)
        {
            if (value == NULL
             || !bbtc_cli_parse_model(value, &opts->model))
            {
                bbtc_cli_error("--model: unknown model '%s' "
                               "(expected one of G1, G2, G5, G6, G7, G8, GI, GS, RA4)",
                    value ? value : "(missing)");
                return 1;
            }
            opts->has_model = true;
        }
        else if (strcmp(key, "bc") == 0)
        {
            if (value == NULL
             || !parse_double_into(value, &opts->bc_value, "bc"))
                return 1;
            opts->has_bc = true;
        }
        else if (strcmp(key, "bc-unit") == 0)
        {
            if (value == NULL)
            {
                bbtc_cli_error("--bc-unit requires a value");
                return 1;
            }
            if (strcmp(value, "lb-in2") == 0)
                opts->bc_unit = BC_UNIT_LB_IN2;
            else if (strcmp(value, "kg-m2") == 0)
                opts->bc_unit = BC_UNIT_KG_M2;
            else
            {
                bbtc_cli_error("--bc-unit: unknown unit '%s' "
                               "(expected lb-in2 or kg-m2)", value);
                return 1;
            }
        }
        else if (strcmp(key, "form-factor") == 0)
        {
            if (value == NULL
             || !parse_double_into(value, &opts->form_factor,
                                      "form-factor"))
                return 1;
            opts->has_form_factor = true;
        }
        else if (strcmp(key, "mass") == 0)
        {
            if (value == NULL
             || !parse_double_into(value, &opts->mass_kg, "mass"))
                return 1;
            opts->has_mass = true;
        }
        else if (strcmp(key, "mass-gr") == 0)
        {
            double gr = 0.0;
            if (value == NULL
             || !parse_double_into(value, &gr, "mass-gr"))
                return 1;
            opts->mass_kg = gr * BBTC_GRAIN_TO_KG;
            opts->has_mass = true;
        }
        else if (strcmp(key, "diameter") == 0)
        {
            if (value == NULL
             || !parse_double_into(value, &opts->diameter_m,
                                      "diameter"))
                return 1;
            opts->has_diameter = true;
        }
        else if (strcmp(key, "diameter-in") == 0)
        {
            double in = 0.0;
            if (value == NULL
             || !parse_double_into(value, &in, "diameter-in"))
                return 1;
            opts->diameter_m = in * BBTC_INCH_TO_M;
            opts->has_diameter = true;
        }
        else if (strcmp(key, "mv") == 0)
        {
            if (value == NULL
             || !parse_double_into(value, &opts->muzzle_velocity_m_per_s,
                                      "mv"))
                return 1;
            opts->has_mv = true;
        }
        /* ---- Launch and geometry ---- */
        else if (strcmp(key, "elevation-deg") == 0)
        {
            double deg = 0.0;
            if (value == NULL
             || !parse_double_into(value, &deg, "elevation-deg"))
                return 1;
            opts->elevation_rad = deg * (3.14159265358979323846 / 180.0);
        }
        else if (strcmp(key, "elevation-rad") == 0)
        {
            if (value == NULL
             || !parse_double_into(value, &opts->elevation_rad,
                                      "elevation-rad"))
                return 1;
        }
        else if (strcmp(key, "azimuth-deg") == 0)
        {
            double deg = 0.0;

            if (value == NULL
             || !parse_double_into(value, &deg, "azimuth-deg"))
                return 1;

            opts->azimuth_rad = deg * (3.14159265358979323846 / 180.0);
        }
        else if (strcmp(key, "azimuth-rad") == 0)
        {
            if (value == NULL
             || !parse_double_into(value, &opts->azimuth_rad,
                                      "azimuth-rad"))
                return 1;
        }
        else if (strcmp(key, "origin-x") == 0)
        {
            if (value == NULL
             || !parse_double_into(value, &opts->origin_x, "origin-x"))
                return 1;
        }
        else if (strcmp(key, "origin-y") == 0)
        {
            if (value == NULL
             || !parse_double_into(value, &opts->origin_y, "origin-y"))
                return 1;
        }
        else if (strcmp(key, "origin-z") == 0)
        {
            if (value == NULL
             || !parse_double_into(value, &opts->origin_z, "origin-z"))
                return 1;
        }
        else if (strcmp(key, "ground-z") == 0)
        {
            if (value == NULL
             || !parse_double_into(value, &opts->ground_z, "ground-z"))
                return 1;
        }

        /* ---- Simulation ---- */
        else if (strcmp(key, "max-time") == 0)
        {
            if (value == NULL
             || !parse_double_into(value, &opts->max_time_s, "max-time"))
                return 1;
        }
        else if (strcmp(key, "max-distance") == 0)
        {
            if (value == NULL
             || !parse_double_into(value, &opts->max_distance_m,
                                      "max-distance"))
                return 1;
        }
        else if (strcmp(key, "sample-interval") == 0)
        {
            if (value == NULL
             || !parse_double_into(value, &opts->sample_interval_s,
                                      "sample-interval"))
                return 1;
        }
        /* ---- Atmosphere ---- */
        else if (strcmp(key, "atmosphere") == 0)
        {
            if (value == NULL)
            {
                bbtc_cli_error("--atmosphere requires a value");
                return 1;
            }
            if (strcmp(value, "std") == 0)
                opts->atmosphere = ATMOSPHERE_STD;

            else if (strcmp(value, "vacuum") == 0)
            {
                opts->atmosphere          = ATMOSPHERE_VACUUM;
                opts->density_kg_m3       = 0.0;
                opts->pressure_pa         = 0.0;
                opts->sound_speed_m_per_s = 0.0;
            }
            else
            {
                bbtc_cli_error("--atmosphere: unknown mode '%s' "
                               "(expected std or vacuum)", value);
                return 1;
            }
        }
        else if (strcmp(key, "temperature") == 0)
        {
            if (value == NULL
             || !parse_double_into(value, &opts->temperature_k,
                                      "temperature"))
                return 1;
        }
        else if (strcmp(key, "pressure") == 0)
        {
            if (value == NULL
             || !parse_double_into(value, &opts->pressure_pa,
                                      "pressure"))
                return 1;
        }
        else if (strcmp(key, "density") == 0)
        {
            if (value == NULL
             || !parse_double_into(value, &opts->density_kg_m3,
                                      "density"))
                return 1;
        }
        else if (strcmp(key, "sound-speed") == 0)
        {
            if (value == NULL
             || !parse_double_into(value, &opts->sound_speed_m_per_s,
                                      "sound-speed"))
                return 1;
        }
        else if (strcmp(key, "gravity") == 0)
        {
            if (value == NULL
             || !parse_double_into(value, &opts->gravity_m_s2,
                                      "gravity"))
                return 1;
        }
        /* ---- Output ---- */
        else if (strcmp(key, "format") == 0)
        {
            if (value == NULL)
            {
                bbtc_cli_error("--format requires a value");
                return 1;
            }
            if (strcmp(value, "csv") == 0)       opts->format = FORMAT_CSV;
            else if (strcmp(value, "tsv") == 0)  opts->format = FORMAT_TSV;
            else if (strcmp(value, "json") == 0) opts->format = FORMAT_JSON;
            else
            {
                bbtc_cli_error("--format: unknown format '%s' "
                               "(expected csv, tsv, or json)", value);
                return 1;
            }
        }
        else if (strcmp(key, "output") == 0)
        {
            if (value == NULL)
            {
                bbtc_cli_error("--output requires a file path");
                return 1;
            }
            opts->output_path = value;
        }
        else if (strcmp(key, "summary") == 0)
        {
            opts->summary_forced = true;
        }
        else if (strcmp(key, "quiet") == 0)
        {
            opts->quiet = true;
        }
        else if (strcmp(key, "color") == 0)
        {
            if (value == NULL)
            {
                bbtc_cli_error("--color requires a value");
                return 1;
            }
            if (strcmp(value, "auto") == 0)
                opts->color_mode = COLOR_AUTO;

            else if (strcmp(value, "always") == 0)
                opts->color_mode = COLOR_ALWAYS;

            else if (strcmp(value, "never") == 0)
                opts->color_mode = COLOR_NEVER;
            else
            {
                bbtc_cli_error("--color: unknown mode '%s' "
                               "(expected auto, always, or never)", value);
                return 1;
            }
        }
        else
        {
            bbtc_cli_error("unknown option '--%s'", key);
            return 1;
        }
    }

    /* ---- Cross-option validation ---- */

    if (!opts->has_model)
    {
        bbtc_cli_error("--model is required");
        return 1;
    }
    if (!opts->has_mass)
    {
        bbtc_cli_error("--mass (or --mass-gr) is required");
        return 1;
    }
    if (!opts->has_diameter)
    {
        bbtc_cli_error("--diameter (or --diameter-in) is required");
        return 1;
    }
    if (!opts->has_mv)
    {
        bbtc_cli_error("--mv is required");
        return 1;
    }
    if (!opts->has_bc && !opts->has_form_factor)
    {
        bbtc_cli_error("--bc or --form-factor is required");
        return 1;
    }
    if (opts->has_bc && opts->has_form_factor)
    {
        bbtc_cli_error("--bc and --form-factor are mutually exclusive");
        return 1;
    }
    if (opts->mass_kg <= 0.0)
    {
        bbtc_cli_error("--mass: must be strictly positive");
        return 1;
    }
    if (opts->diameter_m <= 0.0)
    {
        bbtc_cli_error("--diameter: must be strictly positive");
        return 1;
    }
    if (opts->muzzle_velocity_m_per_s <= 0.0)
    {
        bbtc_cli_error("--mv: must be strictly positive");
        return 1;
    }
    if (opts->max_time_s <= 0.0)
    {
        bbtc_cli_error("--max-time: must be strictly positive");
        return 1;
    }
    if (opts->max_distance_m <= 0.0)
    {
        bbtc_cli_error("--max-distance: must be strictly positive");
        return 1;
    }
    if (opts->sample_interval_s <= 0.0)
    {
        bbtc_cli_error("--sample-interval: must be strictly positive");
        return 1;
    }

    return 0;
}


static bbtc_status_e file_write_cb(void* const user_data,
                                   const char* const data,
                                   const size_t length)
{
    FILE* const f = (FILE*)user_data;

    const size_t written = fwrite(data, 1, length, f);

    if (written != length)
        return BBTC_STATUS_NUMERICAL_FAILURE;

    return BBTC_STATUS_SUCCESS;
}


static void print_summary(FILE* const out,
                          const trajectory_opts_t* const opts,
                          const bbtc_eb_trajectory_result_double_t* const result,
                          const bbtc_eb_reference_drag_catalog_entry_t* const entry,
                          const size_t sample_count_this_run,
                          const bbtc_status_e run_status,
                          const char* const output_description)
{
    const char* termination_text =
        bbtc_eb_trajectory_termination_string(result->termination);

    const char* termination_color = bbtc_c(BBTC_C_GREEN);
    if (result->termination == BBTC_EB_TRAJECTORY_INTEGRATION_FAILED
     || result->termination == BBTC_EB_TRAJECTORY_NOT_RUN)
    {
        termination_color = bbtc_c(BBTC_C_RED);
    }

    else if (result->termination == BBTC_EB_TRAJECTORY_SAMPLE_BUFFER_FULL)
        termination_color = bbtc_c(BBTC_C_YELLOW);

    fprintf(out, "%sTrajectory summary%s\n",
            bbtc_c(BBTC_C_BOLD), bbtc_c(BBTC_C_RESET));

    fprintf(out, "  %-16s %s%s%s\n",
            "Model:",
            bbtc_c(BBTC_C_BOLD), entry->name, bbtc_c(BBTC_C_RESET));

    fprintf(out, "  %-16s %.6g\n", "Form factor:",
            opts->has_bc ? opts->form_factor : opts->form_factor);

    if (opts->has_bc)
    {
        const char* const unit_str = opts->bc_unit == BC_UNIT_LB_IN2
                                   ? "lb/in^2" : "kg/m^2";

        fprintf(out, "  %-16s %.6g %s\n", "BC:", opts->bc_value, unit_str);
    }
    fprintf(out, "  %-16s %.6g kg  (%.1f gr)\n", "Mass:",
            opts->mass_kg, opts->mass_kg / BBTC_GRAIN_TO_KG);
    fprintf(out, "  %-16s %.6g m  (%.3f in)\n", "Diameter:",
            opts->diameter_m, opts->diameter_m / BBTC_INCH_TO_M);
    fprintf(out, "  %-16s %.6g m/s @ %.4f deg\n", "Muzzle:",
            opts->muzzle_velocity_m_per_s,
            opts->elevation_rad * (180.0 / 3.14159265358979323846));

    fprintf(out, "  %-16s %s%s%s\n",
            "Termination:",
            termination_color, termination_text, bbtc_c(BBTC_C_RESET));
    fprintf(out, "  %-16s %.6g s\n", "Flight time:", result->flight_time_s);
    fprintf(out, "  %-16s %.6g m\n", "Max height:", result->max_height_m);
    fprintf(out, "  %-16s %.6g m\n", "Max range:", result->max_range_m);
    fprintf(out, "  %-16s %zu", "Samples:", result->sample_count);

    if (output_description != NULL && result->sample_count > 0)
        fprintf(out, " -> %s", output_description);

    fputs("\n", out);

    if (run_status != BBTC_STATUS_SUCCESS)
    {
        fprintf(out, "  %-16s %s%s%s\n",
                "Run status:",
                bbtc_c(BBTC_C_RED),
                bbtc_cli_status_string(run_status),
                bbtc_c(BBTC_C_RESET));
    }

    (void)sample_count_this_run;
}


int cmd_trajectory_run(const int argc, char* const argv[])
{
    trajectory_opts_t opts;
    opts_defaults(&opts);

    const int parse_rc = parse_opts(argc, argv, &opts);
    if (parse_rc < 0)
    {
        fputs(k_help_text, stdout);
        return 0;
    }
    if (parse_rc > 0)
    {
        fprintf(stderr, "Try 'bbtc trajectory --help' for usage.\n");
        return 1;
    }

    /* Apply color mode. */
    if (opts.color_mode == COLOR_ALWAYS)
        bbtc_color_set_enabled(true);
    else if (opts.color_mode == COLOR_NEVER)
        bbtc_color_set_enabled(false);
    else
        bbtc_color_init(false, 2);

    /* Look up catalog metadata for early model-availability check. */
    bbtc_eb_reference_drag_catalog_entry_t entry = {0};

    bbtc_status_e status = bbtc_eb_reference_drag_catalog_get(opts.model, &entry);

    if (status != BBTC_STATUS_SUCCESS)
    {
        bbtc_cli_error("failed to look up model: %s",
                       bbtc_cli_status_string(status));
        return 2;
    }
    if (!entry.built_in_available)
    {
        bbtc_cli_error("model %s is not available as a built-in Cd/Mach table "
                       "(GL is a historical G-function, not a Cd/Mach model)",
                       entry.name);
        return 2;
    }

    /* Compute form factor from BC if --bc was given. */
    if (opts.has_bc)
    {
        const double sd    = opts.mass_kg / (opts.diameter_m * opts.diameter_m);
        const double bc_si = (opts.bc_unit == BC_UNIT_LB_IN2)
                           ? opts.bc_value * BBTC_LB_PER_IN2_TO_KG_PER_M2
                           : opts.bc_value;

        status = bbtc_eb_reference_drag_form_factor_double(sd, bc_si, &opts.form_factor);

        if (status != BBTC_STATUS_SUCCESS)
        {
            bbtc_cli_error("failed to compute form factor from BC "
                           "(SD=%.6g kg/m^2, BC=%.6g kg/m^2): %s",
                           sd, bc_si, bbtc_cli_status_string(status));
            return 2;
        }
    }

    /* Build the trajectory input record. */
    bbtc_eb_trajectory_input_double_t input = {0};
    input.projectile.principal_inertia.moment_about_x_kg_m2 =
        opts.mass_kg * opts.diameter_m * opts.diameter_m * 0.5;

    input.projectile.principal_inertia.moment_about_y_kg_m2 =
        opts.mass_kg * opts.diameter_m * opts.diameter_m * 0.4;

    input.projectile.principal_inertia.moment_about_z_kg_m2 =
        input.projectile.principal_inertia.moment_about_y_kg_m2;

    input.projectile.mass_kg              = opts.mass_kg;
    input.projectile.reference_diameter_m = opts.diameter_m;
    input.projectile.reference_area_m2 =
        3.14159265358979323846 * (opts.diameter_m * 0.5)
        * (opts.diameter_m * 0.5);

    input.model                   = opts.model;
    input.form_factor             = opts.form_factor;
    input.muzzle_velocity_m_per_s = opts.muzzle_velocity_m_per_s;
    input.launch_elevation_rad    = opts.elevation_rad;
    input.launch_azimuth_rad      = opts.azimuth_rad;
    input.origin_position_m       = (bbtc_eb_vec3_double_t)
    {
        .x = opts.origin_x,
        .y = opts.origin_y,
        .z = opts.origin_z
    };

    input.atmosphere.air_velocity_world_m_per_s =
        (bbtc_eb_vec3_double_t){ 0.0, 0.0, 0.0 };
    input.atmosphere.temperature_k          = opts.temperature_k;
    input.atmosphere.absolute_pressure_pa   = opts.pressure_pa;
    input.atmosphere.air_density_kg_per_m3  = opts.density_kg_m3;
    input.atmosphere.speed_of_sound_m_per_s = opts.sound_speed_m_per_s;

    input.reference_frame.gravitational_acceleration_reference_m_per_s2 =
        (bbtc_eb_vec3_double_t){ 0.0, 0.0, opts.gravity_m_s2 };
    input.reference_frame.reference_frame_origin_acceleration_reference_m_per_s2 =
        (bbtc_eb_vec3_double_t){ 0.0, 0.0, 0.0 };
    input.reference_frame.reference_frame_angular_velocity_reference_rad_per_s =
        (bbtc_eb_vec3_double_t){ 0.0, 0.0, 0.0 };
    input.reference_frame.reference_frame_angular_acceleration_reference_rad_per_s2 =
        (bbtc_eb_vec3_double_t){ 0.0, 0.0, 0.0 };

    input.ground_z_m        = opts.ground_z;
    input.max_time_s        = opts.max_time_s;
    input.max_distance_m    = opts.max_distance_m;
    input.sample_interval_s = opts.sample_interval_s;

    /* Estimate sample buffer size. */
    const double est_f = opts.max_time_s / opts.sample_interval_s + 16.0;
    if (est_f < 16.0 || est_f > 1.0e7)
    {
        bbtc_cli_error("estimated sample count %.0f is out of range "
                       "(adjust --max-time or --sample-interval)", est_f);
        return 2;
    }

    const size_t est = (size_t)ceil(est_f);

    bbtc_eb_trajectory_sample_double_t* const samples =
        malloc(est * sizeof(*samples));
    if (samples == NULL)
    {
        bbtc_cli_error("out of memory (need %zu samples)", est);
        return 2;
    }

    bbtc_eb_trajectory_result_double_t result = {0};
    const bbtc_status_e run_status = bbtc_eb_trajectory_run_double(&input,
                                                                   samples,
                                                                   est,
                                                                   &result);

    if (run_status != BBTC_STATUS_SUCCESS
        && result.termination != BBTC_EB_TRAJECTORY_INTEGRATION_FAILED)
    {
        bbtc_cli_error("trajectory run failed: %s",
                       bbtc_cli_status_string(run_status));
        free(samples);
        return 2;
    }

    /* Open output. */
    FILE* out      = stdout;
    bool close_out = false;

    if (opts.output_path != NULL)
    {
        out = fopen(opts.output_path, "w");
        if (out == NULL)
        {
            bbtc_cli_error("cannot open '%s' for writing",
                           opts.output_path);
            free(samples);
            return 3;
        }
        close_out = true;
    }

    /* Export samples. */
    bbtc_eb_trajectory_export_format_e export_fmt =
        BBTC_EB_TRAJECTORY_EXPORT_CSV;

    if (opts.format == FORMAT_TSV)
        export_fmt = BBTC_EB_TRAJECTORY_EXPORT_TSV;

    else if (opts.format == FORMAT_JSON)
        export_fmt = BBTC_EB_TRAJECTORY_EXPORT_JSON;

    const bbtc_status_e export_status =
        bbtc_eb_trajectory_export_double(samples, result.sample_count, export_fmt,
                                         file_write_cb, out);

    if (close_out)
        fclose(out);

    if (export_status != BBTC_STATUS_SUCCESS)
    {
        bbtc_cli_error("failed to export samples: %s",
                       bbtc_cli_status_string(export_status));
        free(samples);
        return 3;
    }

    /* Show summary if appropriate. */
    const bool show_summary =
        (opts.output_path != NULL || opts.summary_forced) && !opts.quiet;

    if (show_summary)
    {
        print_summary(stderr, &opts, &result, &entry,
                      result.sample_count, run_status, opts.output_path);
    }

    free(samples);

    return run_status == BBTC_STATUS_SUCCESS ? 0 : 2;
}
