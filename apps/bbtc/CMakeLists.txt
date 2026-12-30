# apps/bbtc/CMakeLists.txt
#
# The library target is named `bbtc`, so the CLI executable needs a
# different CMake target name to avoid a global target-name collision.
# OUTPUT_NAME sets the produced binary back to "bbtc", so users invoke
# `bbtc trajectory ...` normally.

add_executable(
    bbtc_cli
    main.c
    color.c
    common.c
    cmd_trajectory.c
    cmd_drag.c
)

target_link_libraries(
    bbtc_cli
    PRIVATE
        bbtc::bbtc
)

target_compile_features(
    bbtc_cli
    PRIVATE
        c_std_23
)

set_target_properties(
    bbtc_cli
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
        OUTPUT_NAME bbtc
)

target_compile_definitions(
    bbtc_cli
    PRIVATE
        BBTC_VERSION="${PROJECT_VERSION}"
)
