# CMakeLists.txt
cmake_minimum_required(VERSION 3.22)

project(
    BBTC
    VERSION 0.1.0
    DESCRIPTION "BMAGS' Ballistic Trajectory Calculator"
    HOMEPAGE_URL "https://github.com/BMAGS6/BBTC"
    LANGUAGES C
)

set(BBTC_BUILD_TESTS_DEFAULT OFF)

if(PROJECT_IS_TOP_LEVEL)
    set(BBTC_BUILD_TESTS_DEFAULT ON)
endif()

option(
    BBTC_BUILD_TESTS
    "Build the BBTC test suite"
    "${BBTC_BUILD_TESTS_DEFAULT}"
)

unset(BBTC_BUILD_TESTS_DEFAULT)

add_library(
    bbtc
    STATIC
    include/bbtc/bbtc.h
    include/bbtc/diagnostics.h
    include/bbtc/external_ballistics.h
    include/bbtc/external_ballistics/aerodynamic_angles.h
    include/bbtc/external_ballistics/aerodynamic_coefficients.h
    include/bbtc/external_ballistics/aerodynamic_coefficient_provider.h
    include/bbtc/external_ballistics/baseline_rotational_damping_model.h
    include/bbtc/external_ballistics/body_rate_aerodynamic_coefficient_provider.h
    include/bbtc/external_ballistics/body_rate_aerodynamic_coefficient_composition.h
    include/bbtc/external_ballistics/aerodynamic_force_moment.h
    include/bbtc/external_ballistics/basic_aerodynamic_model.h
    include/bbtc/external_ballistics/basic_aerodynamic_model_provider.h
    include/bbtc/external_ballistics/body_relative_air.h
    include/bbtc/external_ballistics/constant_drag.h
    include/bbtc/external_ballistics/dimensionless_body_rates.h
    include/bbtc/external_ballistics/environment.h
    include/bbtc/external_ballistics/environment_provider.h
    include/bbtc/external_ballistics/atmosphere_sample.h
    include/bbtc/external_ballistics/atmosphere_provider.h
    include/bbtc/external_ballistics/wind_provider.h
    include/bbtc/external_ballistics/environment_composition.h
    include/bbtc/external_ballistics/force_moment.h
    include/bbtc/external_ballistics/inertial_aerodynamic_provider.h
    include/bbtc/external_ballistics/rate_aware_inertial_aerodynamic_provider.h
    include/bbtc/external_ballistics/inertial_constant_drag_provider.h
    include/bbtc/external_ballistics/inertial_vacuum.h
    include/bbtc/external_ballistics/inertial_vacuum_provider.h
    include/bbtc/external_ballistics/integrator.h
    include/bbtc/external_ballistics/projectile.h
    include/bbtc/external_ballistics/quaternion.h
    include/bbtc/external_ballistics/reference_frame.h
    include/bbtc/external_ballistics/reference_frame_provider.h
    include/bbtc/external_ballistics/reference_drag_catalog.h
    include/bbtc/external_ballistics/reference_drag_cd_table.h
    include/bbtc/external_ballistics/reference_drag_builtin.h
    include/bbtc/external_ballistics/reference_drag_provider.h
    include/bbtc/external_ballistics/trajectory.h
    include/bbtc/external_ballistics/trajectory_export.h
    include/bbtc/numerics/linear_table.h
    include/bbtc/external_ballistics/relative_air.h
    include/bbtc/external_ballistics/state.h
    include/bbtc/external_ballistics/state_derivative.h
    include/bbtc/external_ballistics/state_derivative_provider.h
    include/bbtc/external_ballistics/vector.h
    include/bbtc/internal_ballistics.h
    include/bbtc/internal_ballistics/caloric_reference.h
    include/bbtc/internal_ballistics/first_order_virial_gas_model.h
    include/bbtc/internal_ballistics/noble_abel_gas_model.h
    include/bbtc/internal_ballistics/geometry.h
    include/bbtc/internal_ballistics/initial_gas_state.h
    include/bbtc/internal_ballistics/initial_gas_closure.h
    include/bbtc/internal_ballistics/initial_propellant_condition.h
    include/bbtc/internal_ballistics/loading_state.h
    include/bbtc/internal_ballistics/projectile.h
    include/bbtc/internal_ballistics/propellant_burn_kinetics.h
    include/bbtc/internal_ballistics/propellant_charge.h
    include/bbtc/internal_ballistics/propellant_grain_geometry.h
    include/bbtc/internal_ballistics/propellant_mass.h
    include/bbtc/internal_ballistics/propellant_thermochemistry.h
    include/bbtc/internal_ballistics/propellant_source_rate.h
    include/bbtc/internal_ballistics/reduced_gas_thermodynamics.h
    include/bbtc/precision.h
    include/bbtc/status.h
    src/diagnostics.c
    src/external/aerodynamic_angles.c
    src/external/aerodynamic_coefficient_provider.c
    src/external/body_rate_aerodynamic_coefficient_provider.c
    src/external/body_rate_aerodynamic_coefficient_composition.c
    src/external/aerodynamic_force_moment.c
    src/external/basic_aerodynamic_model.c
    src/external/basic_aerodynamic_model_provider.c
    src/external/baseline_rotational_damping_model.c
    src/external/body_relative_air.c
    src/external/constant_drag.c
    src/external/dimensionless_body_rates.c
    src/external/environment.c
    src/external/environment_provider.c
    src/external/atmosphere_sample.c
    src/external/atmosphere_provider.c
    src/external/wind_provider.c
    src/external/environment_composition.c
    src/external/environment_request_validation_internal.h
    src/external/force_moment.c
    src/external/inertial_aerodynamic_provider.c
    src/external/rate_aware_inertial_aerodynamic_provider.c
    src/external/inertial_constant_drag_provider.c
    src/external/inertial_vacuum.c
    src/external/inertial_vacuum_provider.c
    src/external/integrator.c
    src/external/math.c
    src/external/math_internal.h
    src/external/projectile.c
    src/external/reference_frame.c
    src/external/reference_frame_provider.c
    src/external/reference_drag_catalog.c
    src/external/reference_drag_cd_table.c
    src/external/reference_drag_builtin.c
    src/external/reference_drag_builtin_data.c
    src/external/reference_drag_provider.c
    src/external/trajectory.c
    src/external/trajectory_export.c
    src/external/reference_drag_builtin_internal.h
    src/numerics/linear_table.c
    src/external/relative_air.c
    src/external/state.c
    src/external/state_derivative.c
    src/external/state_derivative_provider.c
    src/internal/caloric_reference.c
    src/internal/first_order_virial_gas_model.c
    src/internal/noble_abel_gas_model.c
    src/internal/geometry.c
    src/internal/initial_gas_state.c
    src/internal/initial_gas_closure.c
    src/internal/initial_propellant_condition.c
    src/internal/loading_state.c
    src/internal/projectile.c
    src/internal/pressure_burn_table.c
    src/internal/pressure_power_burn_kinetics.c
    src/internal/propellant_charge.c
    src/internal/propellant_grain_geometry.c
    src/internal/propellant_mass.c
    src/internal/propellant_thermochemistry.c
    src/internal/propellant_source_rate.c
    src/internal/reduced_gas_thermodynamics.c
    src/precision.c
    src/status.c
)

add_library(bbtc::bbtc ALIAS bbtc)

# ISO C math functions may live in a separate platform math library on Unix.
if(UNIX)
    target_link_libraries(
        bbtc
        PUBLIC
            m
    )
endif()

target_include_directories(
    bbtc
    PUBLIC
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
        "$<INSTALL_INTERFACE:include>"
)

target_compile_features(
    bbtc
    PUBLIC
        c_std_23
)

set_target_properties(
    bbtc
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

# EB5.2 A1-N5 production *candidate*: opt-in until production qualification.
# This toggle does not alter the sealed EB5.1 default library/test baseline.
option(BBTC_ENABLE_USSA76_A1 "Build experimental direct USSA76 A1 provider" OFF)

if(BBTC_ENABLE_USSA76_A1)
    if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux"
       OR NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$")
        message(FATAL_ERROR "Initial USSA76 A1 profile requires Linux x86-64")
    endif()

    set(BBTC_A1_FP_FLAGS -fno-fast-math -ffp-contract=off)
    if(CMAKE_C_COMPILER_ID STREQUAL "GNU")
        list(APPEND BBTC_A1_FP_FLAGS
             -frounding-math -ftrapping-math -fexcess-precision=standard)
    elseif(CMAKE_C_COMPILER_ID STREQUAL "Clang")
        list(APPEND BBTC_A1_FP_FLAGS -ffp-model=strict)
    else()
        message(FATAL_ERROR "Initial USSA76 A1 profile requires GCC or Clang")
    endif()

    target_sources(bbtc PRIVATE
        include/bbtc/external_ballistics/ussa76_a1.h
        include/bbtc/external_ballistics/ussa76_a1_provider.h
        src/external/ussa76_a1_float.c
        src/external/ussa76_a1_double.c
        src/external/ussa76_a1_long_double.c
        src/external/ussa76_a1_provider.c
        src/external/ussa76_a1_family_impl.h
        src/external/ussa76_a1_exact_internal.h
    )

    # Apply the audited compiler/fenv options ONLY to A1 model translation
    # units, not to any sealed EB5.1 source or a host's other C code.
    set_source_files_properties(
        src/external/ussa76_a1_float.c
        src/external/ussa76_a1_double.c
        src/external/ussa76_a1_long_double.c
        src/external/ussa76_a1_provider.c
        PROPERTIES COMPILE_OPTIONS "${BBTC_A1_FP_FLAGS}"
    )

    target_compile_definitions(bbtc PUBLIC BBTC_HAS_USSA76_A1=1)
    unset(BBTC_A1_FP_FLAGS)
endif()

# Experimental A2-P1 evaluates upper-atmosphere KINETIC TEMPERATURE ONLY.
# A2 species densities, public result types and EB5.1 bridging come later;
# enabling this option must not alter the default EB5.1/A1 configuration.
option(
    BBTC_ENABLE_USSA76_A2_TEMPERATURE
    "Build experimental USSA76 A2 upper temperature-only kernel"
    OFF
)

# A2-P2 is separately opt-in and always depends on the A2-P1 kernel.
# This preserves both the default-off build and temperature-only experiments.
option(
    BBTC_ENABLE_USSA76_A2_SPECIES
    "Build experimental USSA76 A2 neutral-species number-density kernel"
    OFF
)
if(BBTC_ENABLE_USSA76_A2_SPECIES AND NOT BBTC_ENABLE_USSA76_A2_TEMPERATURE)
    message(FATAL_ERROR "USSA76 A2 species requires BBTC_ENABLE_USSA76_A2_TEMPERATURE=ON")
endif()

# A2-P3 exposes an opt-in source-defined kinetic-temperature/species result.
# The result is available only when both private physics kernels are enabled.
# It does not imply that continuum aerodynamics or sound speed are applicable.
option(
    BBTC_ENABLE_USSA76_A2_RESULT
    "Build experimental full USSA76 A2 upper-atmosphere result"
    OFF
)
if(BBTC_ENABLE_USSA76_A2_RESULT AND NOT BBTC_ENABLE_USSA76_A2_SPECIES)
    message(FATAL_ERROR "USSA76 A2 result requires BBTC_ENABLE_USSA76_A2_SPECIES=ON")
endif()

# A2-P4a is a separately gated source-domain dispatcher, not a blanket
# EB5.1 atmosphere-provider adapter. Its output carries either A1's existing
# four-field sample or A2's richer species result, tagged without conversion.
# A1 and A2-P3 must both be enabled explicitly; their other prerequisites
# are enforced above (A1) and by the A2 result gate (A2-P1/P2/P3).
option(
    BBTC_ENABLE_USSA76_A2_DISPATCH
    "Build experimental direct A1/A2 USSA76 geometric-altitude dispatcher"
    OFF
)
if(BBTC_ENABLE_USSA76_A2_DISPATCH
   AND (NOT BBTC_ENABLE_USSA76_A1 OR NOT BBTC_ENABLE_USSA76_A2_RESULT))
    message(FATAL_ERROR
        "USSA76 A2 dispatch requires BBTC_ENABLE_USSA76_A1=ON and "
        "BBTC_ENABLE_USSA76_A2_RESULT=ON")
endif()

# A2-P4b maps caller-defined Cartesian positions to GEOMETRIC altitude and
# delegates unchanged to the P4a tagged direct dispatcher. This must not
# advertise an EB5.1 four-field provider for the rarefied A2 atmosphere.
option(
    BBTC_ENABLE_USSA76_A2_WORLD
    "Build experimental world-coordinate A1/A2 USSA76 dispatcher adapter"
    OFF
)
if(BBTC_ENABLE_USSA76_A2_WORLD AND NOT BBTC_ENABLE_USSA76_A2_DISPATCH)
    message(FATAL_ERROR
        "USSA76 world adapter requires BBTC_ENABLE_USSA76_A2_DISPATCH=ON")
endif()

if(BBTC_ENABLE_USSA76_A2_TEMPERATURE)
    # Match A1's initial native floating-point qualification profile. This
    # protects the experiment from accidental cross-platform ABI drift.
    if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux"
       OR NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$")
        message(FATAL_ERROR "Initial USSA76 A2 profile requires Linux x86-64")
    endif()

    set(BBTC_A2_FP_FLAGS -fno-fast-math -ffp-contract=off)
    if(CMAKE_C_COMPILER_ID STREQUAL "GNU")
        list(APPEND BBTC_A2_FP_FLAGS
             -frounding-math -ftrapping-math -fexcess-precision=standard)
    elseif(CMAKE_C_COMPILER_ID STREQUAL "Clang")
        list(APPEND BBTC_A2_FP_FLAGS -ffp-model=strict)
    else()
        message(FATAL_ERROR "Initial USSA76 A2 profile requires GCC or Clang")
    endif()

    target_sources(bbtc PRIVATE
        src/external/ussa76_a2_temperature_internal.h
        src/external/ussa76_a2_temperature_family_impl.h
        src/external/ussa76_a2_temperature_float.c
        src/external/ussa76_a2_temperature_double.c
        src/external/ussa76_a2_temperature_long_double.c
    )

    # Only the A2 model TUs receive A2's strict FP options. This does not
    # change sealed EB5.1 code, A1 code, or the host application's flags.
    set_source_files_properties(
        src/external/ussa76_a2_temperature_float.c
        src/external/ussa76_a2_temperature_double.c
        src/external/ussa76_a2_temperature_long_double.c
        PROPERTIES COMPILE_OPTIONS "${BBTC_A2_FP_FLAGS}"
    )

    if(BBTC_ENABLE_USSA76_A2_SPECIES)
        # A2-P2 is a private species-resolved numerical model, not a public
        # EB5.1 atmosphere provider or a continuum sound-speed closure.
        target_sources(bbtc PRIVATE
            src/external/ussa76_a2_species_internal.h
            src/external/ussa76_a2_species_family_impl.h
            src/external/ussa76_a2_species_float.c
            src/external/ussa76_a2_species_double.c
            src/external/ussa76_a2_species_long_double.c
        )
        set_source_files_properties(
            src/external/ussa76_a2_species_float.c
            src/external/ussa76_a2_species_double.c
            src/external/ussa76_a2_species_long_double.c
            PROPERTIES COMPILE_OPTIONS "${BBTC_A2_FP_FLAGS}"
        )
        target_compile_definitions(bbtc PRIVATE BBTC_HAS_USSA76_A2_SPECIES=1)
    endif()

    if(BBTC_ENABLE_USSA76_A2_RESULT)
        # A2-P3 is a public API *candidate*, not an EB5.1 atmosphere provider.
        # Its sample deliberately has no continuum sound-speed field.
        target_sources(bbtc PRIVATE
            include/bbtc/external_ballistics/ussa76_a2.h
            src/external/ussa76_a2_result_family_impl.h
            src/external/ussa76_a2_result_float.c
            src/external/ussa76_a2_result_double.c
            src/external/ussa76_a2_result_long_double.c
        )
        set_source_files_properties(
            src/external/ussa76_a2_result_float.c
            src/external/ussa76_a2_result_double.c
            src/external/ussa76_a2_result_long_double.c
            PROPERTIES COMPILE_OPTIONS "${BBTC_A2_FP_FLAGS}"
        )
        target_compile_definitions(bbtc PUBLIC BBTC_HAS_USSA76_A2_RESULT=1)

        if(BBTC_ENABLE_USSA76_A2_DISPATCH)
            # A2-P4a only dispatches direct geometric altitudes. No speed-of-
            # sound is manufactured for A2, and A1's adapter is unchanged.
            target_sources(bbtc PRIVATE
                include/bbtc/external_ballistics/ussa76_dispatch.h
                src/external/ussa76_dispatch_family_impl.h
                src/external/ussa76_dispatch_float.c
                src/external/ussa76_dispatch_double.c
                src/external/ussa76_dispatch_long_double.c
            )
            set_source_files_properties(
                src/external/ussa76_dispatch_float.c
                src/external/ussa76_dispatch_double.c
                src/external/ussa76_dispatch_long_double.c
                PROPERTIES COMPILE_OPTIONS "${BBTC_A2_FP_FLAGS}"
            )
            target_compile_definitions(bbtc PUBLIC BBTC_HAS_USSA76_A2_DISPATCH=1)

            if(BBTC_ENABLE_USSA76_A2_WORLD)
                # No new atmosphere equations: only a native world-to-altitude
                # projection followed by the existing tagged A1/A2 dispatcher.
                # The shared request validator retains A1-P2 input precedence.
                target_sources(bbtc PRIVATE
                    include/bbtc/external_ballistics/ussa76_world.h
                    src/external/ussa76_world_family_impl.h
                    src/external/ussa76_world_float.c
                    src/external/ussa76_world_double.c
                    src/external/ussa76_world_long_double.c
                )
                set_source_files_properties(
                    src/external/ussa76_world_float.c
                    src/external/ussa76_world_double.c
                    src/external/ussa76_world_long_double.c
                    PROPERTIES COMPILE_OPTIONS "${BBTC_A2_FP_FLAGS}"
                )
                target_compile_definitions(bbtc PUBLIC BBTC_HAS_USSA76_A2_WORLD=1)
            endif()
        endif()
    endif()

    # Indicates that a private, temperature-only kernel was compiled in.
    # It does NOT advertise a released public A2 API or density model.
    target_compile_definitions(bbtc PRIVATE BBTC_HAS_USSA76_A2_TEMPERATURE=1)
    unset(BBTC_A2_FP_FLAGS)
endif()

# Trajectory-2: bbtc command-line program. Enabled by default when
# building as the top-level project; disabled when consumed as a
# subproject.
set(BBTC_BUILD_CLI_DEFAULT OFF)
if(PROJECT_IS_TOP_LEVEL)
    set(BBTC_BUILD_CLI_DEFAULT ON)
endif()

option(
    BBTC_BUILD_CLI
    "Build the bbtc command-line program"
    "${BBTC_BUILD_CLI_DEFAULT}"
)

unset(BBTC_BUILD_CLI_DEFAULT)

if(BBTC_BUILD_CLI)
    add_subdirectory(apps/bbtc)
endif()

if(BBTC_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

# Optional developer-only validation tools. Never linked by bbtc::bbtc.
option(BBTC_BUILD_VVUQ "Build the independent VVUQ developer tools" OFF)
option(BBTC_VVUQ_BUILD_TESTS "Build VVUQ cmocka/CTest self-tests" OFF)
option(BBTC_VVUQ_ORACLE_TESTS
    "Enable reproducible independent Python Fraction oracle tests" OFF)

# A user explicitly requesting the oracle must not get a false-green test run
# merely because the parent VVUQ test gate is disabled.
if(BBTC_VVUQ_ORACLE_TESTS AND NOT BBTC_VVUQ_BUILD_TESTS)
    message(FATAL_ERROR
        "BBTC_VVUQ_ORACLE_TESTS requires BBTC_VVUQ_BUILD_TESTS=ON")
endif()

if(BBTC_VVUQ_BUILD_TESTS AND NOT BBTC_BUILD_VVUQ)
    message(FATAL_ERROR "BBTC_VVUQ_BUILD_TESTS requires BBTC_BUILD_VVUQ=ON")
endif()

if(BBTC_BUILD_VVUQ)
    if(BBTC_VVUQ_BUILD_TESTS AND NOT BBTC_BUILD_TESTS)
        enable_testing()
    endif()
    add_subdirectory(tools/bbtc_vv)
endif()
