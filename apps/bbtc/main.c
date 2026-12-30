/**
 * @file main.c
 * @brief bbtc command-line entry point.
 *
 * Dispatches to subcommands (`trajectory`, `drag`) or handles global
 * flags (`--help`, `--version`).
 *
 * The color module is initialized here based on stderr tty status. This
 * is the stream where errors and summaries go, so basing the auto-detect
 * decision on stderr matches where colored output actually appears.
 *
 * A `--color=MODE` flag before the subcommand is recognized here and
 * applied before dispatch. Subcommands also accept `--color=MODE` in
 * their own argument lists (with the same effect).
 */

#include "cmd_drag.h"
#include "cmd_trajectory.h"
#include "color.h"
#include "common.h"

#include <stdio.h>
#include <string.h>

#ifndef BBTC_VERSION
#   define BBTC_VERSION "unknown"
#endif


static int print_global_help(FILE* const out)
{
    fprintf(out, "%sbbtc%s — BMAGS' Ballistic Trajectory Calculator\n",
            bbtc_c(BBTC_C_BOLD), bbtc_c(BBTC_C_RESET));

    fprintf(out, "Version %s\n\n", BBTC_VERSION);

    fprintf(out, "%sUsage:%s bbtc <command> [options]\n\n",
            bbtc_c(BBTC_C_BOLD), bbtc_c(BBTC_C_RESET));

    fprintf(out, "%sCommands:%s\n", bbtc_c(BBTC_C_BOLD), bbtc_c(BBTC_C_RESET));

    fputs("  trajectory     Run a ballistic trajectory simulation\n"
          "  drag           Inspect built-in reference drag models\n"
          "  help           Show this message\n"
          "  version        Show version\n\n", out);

    fputs( "Run 'bbtc <command> --help' for command-specific options.\n", out);
    return 0;
}


static int print_version(FILE* const out)
{
    fprintf(out, "bbtc %s\n", BBTC_VERSION);
    return 0;
}


int main(const int argc, char* const argv[])
{
    /* Detect tty on stderr by default; --color= can override. */
    bbtc_color_init(false, 2);

    /*
     * Pre-scan leading --color=... so `bbtc --color=always trajectory ...`
     * works without needing the flag inside the subcommand's args.
     */
    int i = 1;
    while (i < argc && strncmp(argv[i], "--color=", 8) == 0)
    {
        const char* const mode = argv[i] + 8;
        if (strcmp(mode, "always") == 0)
            bbtc_color_set_enabled(true);

        else if (strcmp(mode, "never") == 0)
            bbtc_color_set_enabled(false);

        else if (strcmp(mode, "auto") == 0)
            bbtc_color_init(false, 2);

        else
        {
            bbtc_cli_error("unknown --color value '%s' "
                           "(expected auto, always, or never)", mode);
            return 1;
        }

        i++;
    }

    if (i >= argc)
    {
        print_global_help(stderr);
        return 1;
    }

    const char* const cmd = argv[i];

    if (strcmp(cmd, "help") == 0
     || strcmp(cmd, "--help") == 0
     || strcmp(cmd, "-h") == 0)
    {
        return print_global_help(stdout);
    }

    if (strcmp(cmd, "version") == 0
     || strcmp(cmd, "--version") == 0
     || strcmp(cmd, "-V") == 0)
    {
        return print_version(stdout);
    }

    if (strcmp(cmd, "trajectory") == 0)
        return cmd_trajectory_run(argc - (i + 1), argv + (i + 1));

    if (strcmp(cmd, "drag") == 0)
        return cmd_drag_run(argc - (i + 1), argv + (i + 1));

    bbtc_cli_error("unknown command '%s'", cmd);
    fputs( "Try 'bbtc --help' for a list of commands.\n", stderr);
    return 1;
}
