/**
 * @file cmd_drag.c
 * @brief bbtc drag subcommand implementation.
 *
 * Subcommands:
 *   drag list    — enumerate all catalog identities and their status
 *   drag eval    — evaluate Cd at one Mach for a model
 *   drag view    — dump the built-in nodes for a model
 */

#include "cmd_drag.h"
#include "color.h"
#include "common.h"

#include <bbtc/external_ballistics/reference_drag_builtin.h>
#include <bbtc/external_ballistics/reference_drag_catalog.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(__STDC_VERSION__) && __STDC_VERSION__ < 202311L
#   include <stdbool.h>
#endif

static const char* const k_help_text =
    "Usage: bbtc drag <subcommand> [options]\n"
    "\n"
    "Subcommands:\n"
    "  list                     Enumerate catalog identities and status\n"
    "  eval --model NAME --mach VALUE\n"
    "                           Evaluate Cd at one Mach for a model\n"
    "  view --model NAME        Dump the built-in nodes\n"
    "\n"
    "Common options:\n"
    "  --format FMT             Output format: human, csv, json\n"
    "  --color MODE             Color: auto, always, never\n"
    "  --help, -h               Show this help text\n";


typedef enum { FORMAT_HUMAN = 0, FORMAT_CSV = 1, FORMAT_JSON = 2 }
format_e;


static int cmd_list(const int argc, char* const argv[])
{
    format_e fmt = FORMAT_HUMAN;
    int i = 0;
    while (i < argc)
    {
        char key[64];
        const char* value = NULL;
        const int rc = bbtc_cli_next_opt(argc, argv, &i,
                                        key, sizeof(key), &value);
        if (rc <= 0)
        {
            bbtc_cli_error("unexpected argument");
            return 1;
        }
        if (strcmp(key, "format") == 0)
        {
            if (value == NULL)
            {
                bbtc_cli_error("--format requires value");
                return 1;
            }
            if (strcmp(value, "human") == 0)
                fmt = FORMAT_HUMAN;
            else if (strcmp(value, "csv") == 0)
                fmt = FORMAT_CSV;
            else if (strcmp(value, "json") == 0)
                fmt = FORMAT_JSON;
            else
            {
                bbtc_cli_error("unknown --format '%s'", value);
                return 1;
            }
        }
        else if (strcmp(key, "color") == 0)
        {
            if (value == NULL)
            {
                bbtc_cli_error("--color requires value");
                return 1;
            }
            if (strcmp(value, "always") == 0)
                bbtc_color_set_enabled(true);
            else if (strcmp(value, "never") == 0)
                bbtc_color_set_enabled(false);
            else if (strcmp(value, "auto") == 0)
                bbtc_color_init(false, 2);
            else
            {
                bbtc_cli_error("unknown --color '%s'", value);
                return 1;
            }
        }
        else
        {
            bbtc_cli_error("unknown option '--%s'", key);
            return 1;
        }
    }

    static const bbtc_eb_reference_drag_model_e models[] =
    {
        BBTC_EB_REFERENCE_DRAG_G1, BBTC_EB_REFERENCE_DRAG_G2,
        BBTC_EB_REFERENCE_DRAG_G5, BBTC_EB_REFERENCE_DRAG_G6,
        BBTC_EB_REFERENCE_DRAG_G7, BBTC_EB_REFERENCE_DRAG_G8,
        BBTC_EB_REFERENCE_DRAG_GI, BBTC_EB_REFERENCE_DRAG_GL,
        BBTC_EB_REFERENCE_DRAG_GS, BBTC_EB_REFERENCE_DRAG_RA4
    };
    const size_t n = sizeof(models) / sizeof(models[0]);

    if (fmt == FORMAT_CSV)
    {
        puts("model,status,records,mach_min,mach_max,quantity");
        for (size_t k = 0; k < n; ++k)
        {
            bbtc_eb_reference_drag_catalog_entry_t e = {0};
            bbtc_eb_reference_drag_catalog_get(models[k], &e);

            printf("%s,%s,%zu,%.6g,%.6g,%s\n",
                e.name,
                e.built_in_available ? "qualified"
                                     : "excluded",
                e.legacy_record_count,
                e.legacy_mach_min, e.legacy_mach_max,
                e.quantity == BBTC_EB_REFERENCE_DRAG_QUANTITY_CD ? "cd"
                                                                 : "historical_g");
        }
        return 0;
    }
    if (fmt == FORMAT_JSON)
    {
        puts("[");
        for (size_t k = 0; k < n; ++k)
        {
            bbtc_eb_reference_drag_catalog_entry_t e = {0};
            bbtc_eb_reference_drag_catalog_get(models[k], &e);

            printf("%s  {\"model\": \"%s\", \"status\": \"%s\", "
                   "\"records\": %zu, \"mach_min\": %.6g, \"mach_max\": %.6g, "
                   "\"quantity\": \"%s\"}",
                k == 0 ? "" : ",",
                e.name,
                e.built_in_available ? "qualified"
                                     : "excluded",
                e.legacy_record_count,
                e.legacy_mach_min, e.legacy_mach_max,
                e.quantity == BBTC_EB_REFERENCE_DRAG_QUANTITY_CD ? "cd"
                                                                 : "historical_g");
            if (k + 1 == n)
                printf("\n");
            else
                puts(",");
        }
        puts("]");
        return 0;
    }

    /* Human format. */
    printf("%s%-6s %-11s %-8s %-20s %s%s\n",
        bbtc_c(BBTC_C_BOLD),
        "Model", "Status", "Records", "Mach range", "Quantity",
        bbtc_c(BBTC_C_RESET));

        for (size_t k = 0; k < n; ++k)
    {
        bbtc_eb_reference_drag_catalog_entry_t e = {0};
        bbtc_eb_reference_drag_catalog_get(models[k], &e);
        const char* const status_str =
            e.built_in_available ? "qualified" : "excluded";
        const char* const status_color = e.built_in_available
            ? bbtc_c(BBTC_C_GREEN)
            : bbtc_c(BBTC_C_DIM);
        const char* const quantity_str =
            e.quantity == BBTC_EB_REFERENCE_DRAG_QUANTITY_CD
                ? "Cd" : "historical G";
        char range_buf[48];
        snprintf(range_buf, sizeof(range_buf), "%.3f to %.3f",
                 e.legacy_mach_min, e.legacy_mach_max);
        printf("%-6s %s%-11s%s %-8zu %-20s %s\n",
            e.name,
            status_color, status_str, bbtc_c(BBTC_C_RESET),
            e.legacy_record_count,
            range_buf,
            quantity_str);
    }
    return 0;
}


static int cmd_eval(const int argc, char* const argv[])
{
    bool has_model = false;
    bbtc_eb_reference_drag_model_e model = BBTC_EB_REFERENCE_DRAG_G1;
    bool has_mach = false;
    double mach   = 0.0;
    format_e fmt  = FORMAT_HUMAN;

    int i = 0;
    while (i < argc)
    {
        char key[64];
        const char* value = NULL;
        const int rc = bbtc_cli_next_opt(argc, argv, &i,
                                         key, sizeof(key), &value);
        if (rc <= 0)
        {
            bbtc_cli_error("unexpected argument");
            return 1;
        }
        if (strcmp(key, "model") == 0 && value != NULL)
        {
            if (!bbtc_cli_parse_model(value, &model))
            {
                bbtc_cli_error("unknown model '%s'", value);
                return 1;
            }
            has_model = true;
        }
        else if (strcmp(key, "mach") == 0 && value != NULL)
        {
            if (!bbtc_cli_parse_double(value, &mach))
            {
                bbtc_cli_error("invalid --mach '%s'", value);
                return 1;
            }
            has_mach = true;
        }
        else if (strcmp(key, "format") == 0 && value != NULL)
        {
            if (strcmp(value, "human") == 0)
                fmt = FORMAT_HUMAN;
            else if (strcmp(value, "csv") == 0)
                fmt = FORMAT_CSV;
            else if (strcmp(value, "json") == 0)
                fmt = FORMAT_JSON;
            else
            {
                bbtc_cli_error("unknown --format '%s'", value);
                return 1;
            }
        }
        else if (strcmp(key, "color") == 0 && value != NULL)
        {
            if (strcmp(value, "always") == 0)     bbtc_color_set_enabled(true);
            else if (strcmp(value, "never") == 0) bbtc_color_set_enabled(false);
            else if (strcmp(value, "auto") == 0)  bbtc_color_init(false, 2);
        }
        else
        {
            bbtc_cli_error("unknown option or missing value for '--%s'", key);
            return 1;
        }
    }

    if (!has_model) { bbtc_cli_error("--model is required"); return 1; }
    if (!has_mach)  { bbtc_cli_error("--mach is required");  return 1; }

    bbtc_eb_reference_drag_catalog_entry_t e = {0};
    bbtc_status_e status = bbtc_eb_reference_drag_catalog_get(model, &e);
    if (status != BBTC_STATUS_SUCCESS)
    {
        bbtc_cli_error("failed to look up model: %s",
                       bbtc_cli_status_string(status));
        return 2;
    }
    if (!e.built_in_available)
    {
        bbtc_cli_error("model %s is not available as a Cd/Mach table", e.name);
        return 2;
    }

    double cd = 0.0;
    status = bbtc_eb_reference_drag_builtin_evaluate_double(model, mach, &cd);
    if (status == BBTC_STATUS_OUTSIDE_DOMAIN)
    {
        bbtc_cli_error("Mach %.6g is outside %s model range [%.6g, %.6g]",
                       mach, e.name, e.legacy_mach_min, e.legacy_mach_max);
        return 2;
    }
    if (status != BBTC_STATUS_SUCCESS)
    {
        bbtc_cli_error("evaluation failed: %s",
                       bbtc_cli_status_string(status));
        return 2;
    }

    if (fmt == FORMAT_JSON)
    {
        printf("{\"model\": \"%s\", \"mach\": %.6g, \"cd\": %.6g}\n",
               e.name, mach, cd);
    }
    else if (fmt == FORMAT_CSV)
    {
        printf("model,mach,cd\n%s,%.6g,%.6g\n", e.name, mach, cd);
    }
    else
    {
        printf("%s%s%s  Cd(%.6g) = %s%.6g%s\n",
               bbtc_c(BBTC_C_BOLD), e.name, bbtc_c(BBTC_C_RESET),
               mach,
               bbtc_c(BBTC_C_GREEN), cd, bbtc_c(BBTC_C_RESET));
    }
    return 0;
}


static int cmd_view(const int argc, char* const argv[])
{
    bool has_model = false;
    bbtc_eb_reference_drag_model_e model = BBTC_EB_REFERENCE_DRAG_G1;
    format_e fmt = FORMAT_CSV;

    int i = 0;

    while (i < argc)
    {
        char key[64];
        const char* value = NULL;
        const int rc = bbtc_cli_next_opt(argc, argv, &i,
                                         key, sizeof(key), &value);
        if (rc <= 0)
        {
            bbtc_cli_error("unexpected argument");
            return 1;
        }
        if (strcmp(key, "model") == 0 && value != NULL)
        {
            if (!bbtc_cli_parse_model(value, &model))
            {
                bbtc_cli_error("unknown model '%s'", value);
                return 1;
            }
            has_model = true;
        }
        else if (strcmp(key, "format") == 0 && value != NULL)
        {
            if (strcmp(value, "csv") == 0)
                fmt = FORMAT_CSV;
            else if (strcmp(value, "json") == 0)
                fmt = FORMAT_JSON;
            else
            {
                bbtc_cli_error("unknown --format '%s'", value);
                return 1;
            }
        }
        else if (strcmp(key, "color") == 0 && value != NULL)
        {
            if (strcmp(value, "always") == 0)     bbtc_color_set_enabled(true);
            else if (strcmp(value, "never") == 0) bbtc_color_set_enabled(false);
            else if (strcmp(value, "auto") == 0)  bbtc_color_init(false, 2);
        }
        else
        {
            bbtc_cli_error("unknown option or missing value for '--%s'", key);
            return 1;
        }
    }

    if (!has_model) { bbtc_cli_error("--model is required"); return 1; }

    bbtc_eb_reference_drag_catalog_entry_t e = {0};
    bbtc_status_e status = bbtc_eb_reference_drag_catalog_get(model, &e);
    if (status != BBTC_STATUS_SUCCESS || !e.built_in_available)
    {
        bbtc_cli_error("model %s is not available as a Cd/Mach table",
                       e.name);
        return 2;
    }

    const bbtc_eb_reference_drag_node_double_t* nodes = NULL;
    size_t count = 0;
    status = bbtc_eb_reference_drag_builtin_view_double(model, &nodes, &count);
    if (status != BBTC_STATUS_SUCCESS)
    {
        bbtc_cli_error("cannot view model: %s",
                       bbtc_cli_status_string(status));
        return 2;
    }

    if (fmt == FORMAT_JSON)
    {
        puts("[");
        for (size_t k = 0; k < count; ++k)
        {
            printf("%s  {\"mach\": %.17g, \"cd\": %.17g}",
                   k == 0 ? "" : ",",
                   nodes[k].mach, nodes[k].ordinate);
            if (k + 1 == count)
                printf("\n");
            else
                puts(",");
        }
        puts("]");
    }
    else
    {
        puts("mach,cd");
        for (size_t k = 0; k < count; ++k)
            printf("%.17g,%.17g\n", nodes[k].mach, nodes[k].ordinate);
    }
    return 0;
}


int cmd_drag_run(const int argc, char* const argv[])
{
    for (int k = 0; k < argc; ++k)
    {
        if (strcmp(argv[k], "--help") == 0 || strcmp(argv[k], "-h") == 0)
        {
            fputs(k_help_text, stdout);
            return 0;
        }
    }

    if (argc < 1)
    {
        fputs(k_help_text, stderr);
        return 1;
    }

    const char* const subcmd = argv[0];

    if (strcmp(subcmd, "list") == 0)
        return cmd_list(argc - 1, argv + 1);
    if (strcmp(subcmd, "eval") == 0)
        return cmd_eval(argc - 1, argv + 1);
    if (strcmp(subcmd, "view") == 0)
        return cmd_view(argc - 1, argv + 1);

    bbtc_cli_error("unknown drag subcommand '%s'", subcmd);
    fputs("Try 'bbtc drag --help' for usage.\n", stderr);
    return 1;
}
