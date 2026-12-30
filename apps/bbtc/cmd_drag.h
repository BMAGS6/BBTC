/**
 * @file
 * @brief bbtc drag subcommand interface.
 */
#ifndef BBTC_CLI_CMD_DRAG_H
#define BBTC_CLI_CMD_DRAG_H 1

#ifdef __cplusplus
    extern "C" {
#endif

/**
 * @brief Run the drag subcommand.
 *
 * @param argc Argument count after the "drag" token.
 * @param argv Argument vector starting at the first option.
 * @return Process exit code.
 */
int cmd_drag_run(int argc, char* const argv[]);

#ifdef __cplusplus
    } /* extern "C" */
#endif
#endif /* BBTC_CLI_CMD_DRAG_H */
