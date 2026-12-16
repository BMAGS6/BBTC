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
