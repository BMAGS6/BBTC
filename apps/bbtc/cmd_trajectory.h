/**
 * @file cmd_trajectory.h
 * @brief bbtc trajectory subcommand interface.
 */
#ifndef BBTC_CLI_CMD_TRAJECTORY_H
#define BBTC_CLI_CMD_TRAJECTORY_H 1

#ifdef __cplusplus
    extern "C" {
#endif

/**
 * @brief Run the trajectory subcommand.
 *
 * @param argc Argument count after the "trajectory" token.
 * @param argv Argument vector starting at the first option.
 * @return Process exit code: 0 success, 1 usage, 2 runtime, 3 I/O.
 */
int cmd_trajectory_run(const int argc, char* const argv[]);

#ifdef __cplusplus
    } /* extern "C" */
#endif
#endif /* BBTC_CLI_CMD_TRAJECTORY_H */
