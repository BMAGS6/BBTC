add_executable(
    bbtc_test_status
    test_status.c
)

target_link_libraries(
    bbtc_test_status
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_status
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.status
    COMMAND bbtc_test_status
)

# Drag-1a catalog and fail-closed validation; no numerical drag evaluator.
add_executable(
    bbtc_test_eb_reference_drag_catalog
    test_eb_reference_drag_catalog.c
)

target_link_libraries(
    bbtc_test_eb_reference_drag_catalog
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_reference_drag_catalog
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_reference_drag_catalog
    COMMAND bbtc_test_eb_reference_drag_catalog
)

# Drag-1b0: optional offline Python unit tests for provenance tooling.
# The production library does not depend on Python and no source downloading
# occurs during build or test. Keep the compiler-only configuration supported.
find_package(Python3 3.9 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND)
    add_test(
        NAME bbtc.eb_reference_drag_source_comparison_tool
        COMMAND
            "${Python3_EXECUTABLE}"
            -m unittest discover
            -s "${CMAKE_CURRENT_SOURCE_DIR}"
            -p "test_drag_reference_source_comparison.py"
            -v
    )
endif()

# Drag-1b3b: caller-supplied dimensionless Cd(Mach) adapter. These tests use
# manufactured coefficients only; no source dataset is qualified or shipped.
add_executable(
    bbtc_test_eb_reference_drag_cd_table
    test_eb_reference_drag_cd_table.c
)

target_link_libraries(
    bbtc_test_eb_reference_drag_cd_table
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_reference_drag_cd_table
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_reference_drag_cd_table
    COMMAND bbtc_test_eb_reference_drag_cd_table
)

# Drag-1b3c: immutable attributed built-in reference Cd(Mach) datasets.
# Requires that tools/drag/generate_builtin_reference_data.py has been run
# to populate src/external/reference_drag_builtin_data.c. Before that,
# the placeholder file compiles but the tests fail with the intended
# INCONSISTENT_CONFIGURATION signal.
add_executable(
    bbtc_test_eb_reference_drag_builtin
    test_eb_reference_drag_builtin.c
)

target_link_libraries(
    bbtc_test_eb_reference_drag_builtin
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_reference_drag_builtin
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_reference_drag_builtin
    COMMAND bbtc_test_eb_reference_drag_builtin
)

# Drag-1b4: reference-drag aerodynamic coefficient provider.
add_executable(
    bbtc_test_eb_reference_drag_provider
    test_eb_reference_drag_provider.c
)

target_link_libraries(
    bbtc_test_eb_reference_drag_provider
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_reference_drag_provider
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_reference_drag_provider
    COMMAND bbtc_test_eb_reference_drag_provider
)

# Drag-1b4 full EB3.5 integration: reference-drag provider plugged into
# the complete inertial aerodynamic derivative pipeline.
add_executable(
    bbtc_test_eb_reference_drag_provider_integration
    test_eb_reference_drag_provider_integration.c
)

target_link_libraries(
    bbtc_test_eb_reference_drag_provider_integration
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_reference_drag_provider_integration
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_reference_drag_provider_integration
    COMMAND bbtc_test_eb_reference_drag_provider_integration
)

# Drag-1b1: unit-agnostic, checked native-scalar interpolation. This is
# numerical infrastructure only and must not qualify a drag model implicitly.
add_executable(
    bbtc_test_numeric_linear_table
    test_numeric_linear_table.c
)

target_link_libraries(
    bbtc_test_numeric_linear_table
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_numeric_linear_table
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.numeric_linear_table
    COMMAND bbtc_test_numeric_linear_table
)

# Drag-1b2a: exact-rational black-box accuracy CHARACTERIZATION, not physics.
# This optional developer-only protocol links the real native-scalar
# interpolator into a tiny C test driver. Python parses the driver's %a/%La
# output as exact Fractions; no Python runtime is linked into bbtc::bbtc.
# The independent oracle self-tests help prevent a false-green qualification.
if(Python3_Interpreter_FOUND)
    add_executable(
        bbtc_linear_table_oracle_driver
        "${CMAKE_CURRENT_SOURCE_DIR}/../tools/drag/linear_table_oracle_driver.c"
    )

    target_link_libraries(
        bbtc_linear_table_oracle_driver
        PRIVATE
            bbtc::bbtc
    )

    set_target_properties(
        bbtc_linear_table_oracle_driver
        PROPERTIES
            C_EXTENSIONS OFF
            C_STANDARD 23
            C_STANDARD_REQUIRED ON
    )

    add_test(
        NAME bbtc.numeric_linear_oracle_selftest
        COMMAND
            "${Python3_EXECUTABLE}"
            -m unittest discover
            -s "${CMAKE_CURRENT_SOURCE_DIR}"
            -p "test_numeric_linear_oracle.py"
            -v
    )

    add_test(
        NAME bbtc.numeric_linear_oracle
        COMMAND
            "${Python3_EXECUTABLE}"
            "${CMAKE_CURRENT_SOURCE_DIR}/../tools/drag/qualify_linear_table.py"
            --driver "$<TARGET_FILE:bbtc_linear_table_oracle_driver>"
            --cases 256
            --seed 0xB16B2
            --report "${CMAKE_CURRENT_BINARY_DIR}/drag_1b2a_oracle_report.json"
    )
endif()

add_executable(
    bbtc_test_precision
    test_precision.c
)

target_link_libraries(
    bbtc_test_precision
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_precision
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.precision
    COMMAND bbtc_test_precision
)

add_executable(
    bbtc_test_diagnostics
    test_diagnostics.c
)

target_link_libraries(
    bbtc_test_diagnostics
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_diagnostics
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.diagnostics
    COMMAND bbtc_test_diagnostics
)

add_executable(
    bbtc_test_ib_geometry
    test_ib_geometry.c
)

target_link_libraries(
    bbtc_test_ib_geometry
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_ib_geometry
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.ib_geometry
    COMMAND bbtc_test_ib_geometry
)

add_executable(
    bbtc_test_ib_projectile
    test_ib_projectile.c
)

target_link_libraries(
    bbtc_test_ib_projectile
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_ib_projectile
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.ib_projectile
    COMMAND bbtc_test_ib_projectile
)

add_executable(
    bbtc_test_ib_propellant_charge
    test_ib_propellant_charge.c
)

target_link_libraries(
    bbtc_test_ib_propellant_charge
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_ib_propellant_charge
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.ib_propellant_charge
    COMMAND bbtc_test_ib_propellant_charge
)

add_executable(
    bbtc_test_ib_propellant_grain_geometry
    test_ib_propellant_grain_geometry.c
)

target_link_libraries(
    bbtc_test_ib_propellant_grain_geometry
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_ib_propellant_grain_geometry
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.ib_propellant_grain_geometry
    COMMAND bbtc_test_ib_propellant_grain_geometry
)

add_executable(
    bbtc_test_ib_propellant_thermochemistry
    test_ib_propellant_thermochemistry.c
)

target_link_libraries(
    bbtc_test_ib_propellant_thermochemistry
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_ib_propellant_thermochemistry
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.ib_propellant_thermochemistry
    COMMAND bbtc_test_ib_propellant_thermochemistry
)

add_executable(
    bbtc_test_ib_propellant_burn_kinetics
    test_ib_propellant_burn_kinetics.c
)

target_link_libraries(
    bbtc_test_ib_propellant_burn_kinetics
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_ib_propellant_burn_kinetics
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.ib_propellant_burn_kinetics
    COMMAND bbtc_test_ib_propellant_burn_kinetics
)

add_executable(
    bbtc_test_ib_pressure_burn_table
    test_ib_pressure_burn_table.c
)

target_link_libraries(
    bbtc_test_ib_pressure_burn_table
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_ib_pressure_burn_table
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.ib_pressure_burn_table
    COMMAND bbtc_test_ib_pressure_burn_table
)

add_executable(
    bbtc_test_ib_propellant_mass
    test_ib_propellant_mass.c
)

target_link_libraries(
    bbtc_test_ib_propellant_mass
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_ib_propellant_mass
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.ib_propellant_mass
    COMMAND bbtc_test_ib_propellant_mass
)

add_executable(
    bbtc_test_ib_propellant_source_rate
    test_ib_propellant_source_rate.c
)

target_link_libraries(
    bbtc_test_ib_propellant_source_rate
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_ib_propellant_source_rate
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.ib_propellant_source_rate
    COMMAND bbtc_test_ib_propellant_source_rate
)


add_executable(
    bbtc_test_ib_loading_state
    test_ib_loading_state.c
)

target_link_libraries(
    bbtc_test_ib_loading_state
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_ib_loading_state
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.ib_loading_state
    COMMAND bbtc_test_ib_loading_state
)

add_executable(
    bbtc_test_ib_initial_gas_state
    test_ib_initial_gas_state.c
)

target_link_libraries(
    bbtc_test_ib_initial_gas_state
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_ib_initial_gas_state
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.ib_initial_gas_state
    COMMAND bbtc_test_ib_initial_gas_state
)

add_executable(
    bbtc_test_ib_initial_propellant_condition
    test_ib_initial_propellant_condition.c
)

target_link_libraries(
    bbtc_test_ib_initial_propellant_condition
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_ib_initial_propellant_condition
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.ib_initial_propellant_condition
    COMMAND bbtc_test_ib_initial_propellant_condition
)

add_executable(
    bbtc_test_ib_noble_abel_gas_model
    test_ib_noble_abel_gas_model.c
)

target_link_libraries(
    bbtc_test_ib_noble_abel_gas_model
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_ib_noble_abel_gas_model
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.ib_noble_abel_gas_model
    COMMAND bbtc_test_ib_noble_abel_gas_model
)

add_executable(
    bbtc_test_ib_first_order_virial_gas_model
    test_ib_first_order_virial_gas_model.c
)

target_link_libraries(
    bbtc_test_ib_first_order_virial_gas_model
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_ib_first_order_virial_gas_model
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.ib_first_order_virial_gas_model
    COMMAND bbtc_test_ib_first_order_virial_gas_model
)

add_executable(
    bbtc_test_ib_reduced_gas_thermodynamics
    test_ib_reduced_gas_thermodynamics.c
)

target_link_libraries(
    bbtc_test_ib_reduced_gas_thermodynamics
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_ib_reduced_gas_thermodynamics
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.ib_reduced_gas_thermodynamics
    COMMAND bbtc_test_ib_reduced_gas_thermodynamics
)

add_executable(
    bbtc_test_ib_initial_gas_closure
    test_ib_initial_gas_closure.c
)

target_link_libraries(
    bbtc_test_ib_initial_gas_closure
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_ib_initial_gas_closure
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.ib_initial_gas_closure
    COMMAND bbtc_test_ib_initial_gas_closure
)

add_executable(
    bbtc_test_eb_state
    test_eb_state.c
)

target_link_libraries(
    bbtc_test_eb_state
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_state
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_state
    COMMAND bbtc_test_eb_state
)

add_executable(
    bbtc_test_eb_projectile
    test_eb_projectile.c
)

target_link_libraries(
    bbtc_test_eb_projectile
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_projectile
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_projectile
    COMMAND bbtc_test_eb_projectile
)

add_executable(
    bbtc_test_eb_environment
    test_eb_environment.c
)

target_link_libraries(
    bbtc_test_eb_environment
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_environment
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_environment
    COMMAND bbtc_test_eb_environment
)

add_executable(
    bbtc_test_eb_environment_provider
    test_eb_environment_provider.c
)

target_link_libraries(
    bbtc_test_eb_environment_provider
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_environment_provider
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_environment_provider
    COMMAND bbtc_test_eb_environment_provider
)

# Dedicated EB5.1 provider/composition regression: all three native families.
add_executable(
    bbtc_test_eb_environment_composition
    test_eb_environment_composition.c
    test_eb_environment_composition_float.c
    test_eb_environment_composition_double.c
    test_eb_environment_composition_long_double.c
)

target_link_libraries(
    bbtc_test_eb_environment_composition
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_environment_composition
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_environment_composition
    COMMAND bbtc_test_eb_environment_composition
)

add_executable(
    bbtc_test_eb_reference_frame
    test_eb_reference_frame.c
)

target_link_libraries(
    bbtc_test_eb_reference_frame
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_reference_frame
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_reference_frame
    COMMAND bbtc_test_eb_reference_frame
)

add_executable(
    bbtc_test_eb_reference_frame_provider
    test_eb_reference_frame_provider.c
)

target_link_libraries(
    bbtc_test_eb_reference_frame_provider
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_reference_frame_provider
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_reference_frame_provider
    COMMAND bbtc_test_eb_reference_frame_provider
)

add_executable(
    bbtc_test_eb_force_moment
    test_eb_force_moment.c
)

target_link_libraries(
    bbtc_test_eb_force_moment
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_force_moment
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_force_moment
    COMMAND bbtc_test_eb_force_moment
)

add_executable(
    bbtc_test_eb_state_derivative
    test_eb_state_derivative.c
)

target_link_libraries(
    bbtc_test_eb_state_derivative
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_state_derivative
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_state_derivative
    COMMAND bbtc_test_eb_state_derivative
)

add_executable(
    bbtc_test_eb_state_derivative_provider
    test_eb_state_derivative_provider.c
)

target_link_libraries(
    bbtc_test_eb_state_derivative_provider
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_state_derivative_provider
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_state_derivative_provider
    COMMAND bbtc_test_eb_state_derivative_provider
)

add_executable(
    bbtc_test_eb_integrator
    test_eb_integrator.c
)

target_link_libraries(
    bbtc_test_eb_integrator
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_integrator
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_integrator
    COMMAND bbtc_test_eb_integrator
)

add_executable(
    bbtc_test_eb_inertial_vacuum
    test_eb_inertial_vacuum.c
)

target_link_libraries(
    bbtc_test_eb_inertial_vacuum
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_inertial_vacuum
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_inertial_vacuum
    COMMAND bbtc_test_eb_inertial_vacuum
)

add_executable(
    bbtc_test_eb_inertial_vacuum_provider
    test_eb_inertial_vacuum_provider.c
)

target_link_libraries(
    bbtc_test_eb_inertial_vacuum_provider
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_inertial_vacuum_provider
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_inertial_vacuum_provider
    COMMAND bbtc_test_eb_inertial_vacuum_provider
)

add_executable(
    bbtc_test_eb_inertial_vacuum_propagation
    test_eb_inertial_vacuum_propagation.c
)

target_link_libraries(
    bbtc_test_eb_inertial_vacuum_propagation
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_inertial_vacuum_propagation
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_inertial_vacuum_propagation
    COMMAND bbtc_test_eb_inertial_vacuum_propagation
)

add_executable(
    bbtc_test_eb_relative_air
    test_eb_relative_air.c
)

target_link_libraries(
    bbtc_test_eb_relative_air
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_relative_air
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_relative_air
    COMMAND bbtc_test_eb_relative_air
)

add_executable(
    bbtc_test_eb_body_relative_air
    test_eb_body_relative_air.c
)

target_link_libraries(
    bbtc_test_eb_body_relative_air
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_body_relative_air
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_body_relative_air
    COMMAND bbtc_test_eb_body_relative_air
)

add_executable(
    bbtc_test_eb_aerodynamic_angles
    test_eb_aerodynamic_angles.c
)

target_link_libraries(
    bbtc_test_eb_aerodynamic_angles
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_aerodynamic_angles
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_aerodynamic_angles
    COMMAND bbtc_test_eb_aerodynamic_angles
)


add_executable(
    bbtc_test_eb_basic_aerodynamic_model
    test_eb_basic_aerodynamic_model.c
)

target_link_libraries(
    bbtc_test_eb_basic_aerodynamic_model
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_basic_aerodynamic_model
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_basic_aerodynamic_model
    COMMAND bbtc_test_eb_basic_aerodynamic_model
)


add_executable(
    bbtc_test_eb_aerodynamic_coefficient_provider
    test_eb_aerodynamic_coefficient_provider.c
)

target_link_libraries(
    bbtc_test_eb_aerodynamic_coefficient_provider
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_aerodynamic_coefficient_provider
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_aerodynamic_coefficient_provider
    COMMAND bbtc_test_eb_aerodynamic_coefficient_provider
)


add_executable(
    bbtc_test_eb_body_rate_aerodynamic_coefficient_provider
    test_eb_body_rate_aerodynamic_coefficient_provider.c
)

target_link_libraries(
    bbtc_test_eb_body_rate_aerodynamic_coefficient_provider
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_body_rate_aerodynamic_coefficient_provider
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_body_rate_aerodynamic_coefficient_provider
    COMMAND bbtc_test_eb_body_rate_aerodynamic_coefficient_provider
)


add_executable(
    bbtc_test_eb_baseline_rotational_damping_model
    test_eb_baseline_rotational_damping_model.c
)

target_link_libraries(
    bbtc_test_eb_baseline_rotational_damping_model
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_baseline_rotational_damping_model
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_baseline_rotational_damping_model
    COMMAND bbtc_test_eb_baseline_rotational_damping_model
)


add_executable(
    bbtc_test_eb_body_rate_aerodynamic_coefficient_composition
    test_eb_body_rate_aerodynamic_coefficient_composition.c
)

target_link_libraries(
    bbtc_test_eb_body_rate_aerodynamic_coefficient_composition
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_body_rate_aerodynamic_coefficient_composition
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_body_rate_aerodynamic_coefficient_composition
    COMMAND bbtc_test_eb_body_rate_aerodynamic_coefficient_composition
)


add_executable(
    bbtc_test_eb_basic_aerodynamic_model_provider
    test_eb_basic_aerodynamic_model_provider.c
)

target_link_libraries(
    bbtc_test_eb_basic_aerodynamic_model_provider
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_basic_aerodynamic_model_provider
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_basic_aerodynamic_model_provider
    COMMAND bbtc_test_eb_basic_aerodynamic_model_provider
)


add_executable(
    bbtc_test_eb_inertial_aerodynamic_provider
    test_eb_inertial_aerodynamic_provider.c
)

target_link_libraries(
    bbtc_test_eb_inertial_aerodynamic_provider
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_inertial_aerodynamic_provider
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_inertial_aerodynamic_provider
    COMMAND bbtc_test_eb_inertial_aerodynamic_provider
)


add_executable(
    bbtc_test_eb_rate_aware_inertial_aerodynamic_provider
    test_eb_rate_aware_inertial_aerodynamic_provider.c
)

target_link_libraries(
    bbtc_test_eb_rate_aware_inertial_aerodynamic_provider
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_rate_aware_inertial_aerodynamic_provider
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_rate_aware_inertial_aerodynamic_provider
    COMMAND bbtc_test_eb_rate_aware_inertial_aerodynamic_provider
)


add_executable(
    bbtc_test_eb_rate_aware_aerodynamic_validation
    test_eb_rate_aware_aerodynamic_validation.c
)

target_link_libraries(
    bbtc_test_eb_rate_aware_aerodynamic_validation
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_rate_aware_aerodynamic_validation
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_rate_aware_aerodynamic_validation
    COMMAND bbtc_test_eb_rate_aware_aerodynamic_validation
)


add_executable(
    bbtc_test_eb_aerodynamic_force_moment
    test_eb_aerodynamic_force_moment.c
)

target_link_libraries(
    bbtc_test_eb_aerodynamic_force_moment
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_aerodynamic_force_moment
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_aerodynamic_force_moment
    COMMAND bbtc_test_eb_aerodynamic_force_moment
)


add_executable(
    bbtc_test_eb_constant_drag
    test_eb_constant_drag.c
)

target_link_libraries(
    bbtc_test_eb_constant_drag
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_constant_drag
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_constant_drag
    COMMAND bbtc_test_eb_constant_drag
)

add_executable(
    bbtc_test_eb_inertial_constant_drag_provider
    test_eb_inertial_constant_drag_provider.c
)

target_link_libraries(
    bbtc_test_eb_inertial_constant_drag_provider
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_inertial_constant_drag_provider
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_inertial_constant_drag_provider
    COMMAND bbtc_test_eb_inertial_constant_drag_provider
)

add_executable(
    bbtc_test_eb_inertial_constant_drag_propagation
    test_eb_inertial_constant_drag_propagation.c
)

target_link_libraries(
    bbtc_test_eb_inertial_constant_drag_propagation
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_inertial_constant_drag_propagation
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_inertial_constant_drag_propagation
    COMMAND bbtc_test_eb_inertial_constant_drag_propagation
)

add_executable(
    bbtc_test_eb_inertial_aerodynamic_propagation
    test_eb_inertial_aerodynamic_propagation.c
)

target_link_libraries(
    bbtc_test_eb_inertial_aerodynamic_propagation
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_inertial_aerodynamic_propagation
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_inertial_aerodynamic_propagation
    COMMAND bbtc_test_eb_inertial_aerodynamic_propagation
)


add_executable(
    bbtc_test_eb_dimensionless_body_rates
    test_eb_dimensionless_body_rates.c
)

target_link_libraries(
    bbtc_test_eb_dimensionless_body_rates
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_dimensionless_body_rates
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_dimensionless_body_rates
    COMMAND bbtc_test_eb_dimensionless_body_rates
)


add_executable(
    bbtc_test_eb_gyroscopic_baseline
    test_eb_gyroscopic_baseline.c
)

target_link_libraries(
    bbtc_test_eb_gyroscopic_baseline
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_gyroscopic_baseline
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_gyroscopic_baseline
    COMMAND bbtc_test_eb_gyroscopic_baseline
)


add_executable(
    bbtc_test_eb_math_internal
    test_eb_math_internal.c
)

target_include_directories(
    bbtc_test_eb_math_internal
    PRIVATE
        "${PROJECT_SOURCE_DIR}/src"
)

target_link_libraries(
    bbtc_test_eb_math_internal
    PRIVATE
        bbtc::bbtc
)

set_target_properties(
    bbtc_test_eb_math_internal
    PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
)

add_test(
    NAME bbtc.eb_math_internal
    COMMAND bbtc_test_eb_math_internal
)

set(
    BBTC_CONSUMER_FIXTURE_SOURCE_DIR
    "${CMAKE_CURRENT_SOURCE_DIR}/consumer"
)

set(
    BBTC_CONSUMER_FIXTURE_BINARY_DIR
    "${CMAKE_CURRENT_BINARY_DIR}/consumer"
)

configure_file(
    consumer/run_consumer_fixture.cmake.in
    run_consumer_fixture.cmake
    @ONLY
)

add_test(
    NAME bbtc.consumer
    COMMAND
        "${CMAKE_COMMAND}"
        -P
        "${CMAKE_CURRENT_BINARY_DIR}/run_consumer_fixture.cmake"
)

# C++ is optional and is used only to verify public-header interoperability.
if(NOT CMAKE_CXX_COMPILER_LOADED)
    include(CheckLanguage)
    check_language(CXX)

    if(CMAKE_CXX_COMPILER)
        enable_language(CXX)
    endif()
endif()

if(CMAKE_CXX_COMPILER_LOADED)
        add_executable(
        bbtc_test_eb_trajectory_cpp
        test_eb_trajectory_cpp.cpp
    )

    target_link_libraries(
        bbtc_test_eb_trajectory_cpp
        PRIVATE
            bbtc::bbtc
    )

    target_compile_features(
        bbtc_test_eb_trajectory_cpp
        PRIVATE
            cxx_std_11
    )

    set_target_properties(
        bbtc_test_eb_trajectory_cpp
        PROPERTIES
            CXX_EXTENSIONS OFF
    )

    add_test(
        NAME bbtc.eb_trajectory_cpp
        COMMAND bbtc_test_eb_trajectory_cpp
    )
    # Drag-1b3b: C++11 consumer test, registered after the optional C++
    # language probe. Earlier registration silently omitted this test.
    add_executable(
        bbtc_test_eb_reference_drag_cd_table_cpp
        test_eb_reference_drag_cd_table_cpp.cpp
    )

    target_link_libraries(
        bbtc_test_eb_reference_drag_cd_table_cpp
        PRIVATE
            bbtc::bbtc
    )

    set_target_properties(
        bbtc_test_eb_reference_drag_cd_table_cpp
        PROPERTIES
            CXX_EXTENSIONS OFF
            CXX_STANDARD 11
            CXX_STANDARD_REQUIRED ON
    )

    add_test(
        NAME bbtc.eb_reference_drag_cd_table_cpp
        COMMAND bbtc_test_eb_reference_drag_cd_table_cpp
    )

    add_executable(
        bbtc_test_cpp_header
        test_cpp_header.cpp
    )

    target_link_libraries(
        bbtc_test_cpp_header
        PRIVATE
            bbtc::bbtc
    )

    target_compile_features(
        bbtc_test_cpp_header
        PRIVATE
            cxx_std_11
    )

    set_target_properties(
        bbtc_test_cpp_header
        PROPERTIES
            CXX_EXTENSIONS OFF
    )

    add_test(
        NAME bbtc.cpp_header
        COMMAND bbtc_test_cpp_header
    )

        add_executable(
        bbtc_test_eb_reference_drag_provider_cpp
        test_eb_reference_drag_provider_cpp.cpp
    )

    target_link_libraries(
        bbtc_test_eb_reference_drag_provider_cpp
        PRIVATE
            bbtc::bbtc
    )

    target_compile_features(
        bbtc_test_eb_reference_drag_provider_cpp
        PRIVATE
            cxx_std_11
    )

    set_target_properties(
        bbtc_test_eb_reference_drag_provider_cpp
        PROPERTIES
            CXX_EXTENSIONS OFF
    )

    add_test(
        NAME bbtc.eb_reference_drag_provider_cpp
        COMMAND bbtc_test_eb_reference_drag_provider_cpp
    )

    # Trajectory-1: public facade over EB3.5 + B11.
    add_executable(
        bbtc_test_eb_trajectory
        test_eb_trajectory.c
    )

    target_link_libraries(
        bbtc_test_eb_trajectory
        PRIVATE
            bbtc::bbtc
    )

    set_target_properties(
        bbtc_test_eb_trajectory
        PROPERTIES
            C_EXTENSIONS OFF
            C_STANDARD 23
            C_STANDARD_REQUIRED ON
    )

    add_test(
        NAME bbtc.eb_trajectory
        COMMAND bbtc_test_eb_trajectory
    )

    # Trajectory-1 export tests.
    add_executable(
        bbtc_test_eb_trajectory_export
        test_eb_trajectory_export.c
    )

    target_link_libraries(
        bbtc_test_eb_trajectory_export
        PRIVATE
            bbtc::bbtc
    )

    set_target_properties(
        bbtc_test_eb_trajectory_export
        PROPERTIES
            C_EXTENSIONS OFF
            C_STANDARD 23
            C_STANDARD_REQUIRED ON
    )

    add_test(
        NAME bbtc.eb_trajectory_export
        COMMAND bbtc_test_eb_trajectory_export
    )

    # Drag-1b1 independent C++11 link and type-signature consumer.
    add_executable(
        bbtc_test_numeric_linear_table_cpp
        test_numeric_linear_table_cpp.cpp
    )

    target_link_libraries(
        bbtc_test_numeric_linear_table_cpp
        PRIVATE
            bbtc::bbtc
    )

    target_compile_features(
        bbtc_test_numeric_linear_table_cpp
        PRIVATE
            cxx_std_11
    )

    set_target_properties(
        bbtc_test_numeric_linear_table_cpp
        PROPERTIES
            CXX_EXTENSIONS OFF
    )

    add_test(
        NAME bbtc.numeric_linear_table_cpp
        COMMAND bbtc_test_numeric_linear_table_cpp
    )

    # EB5.1 independent C++11 consumer: bound B5 provider calls real C code.
    add_executable(
        bbtc_test_eb_environment_composition_cpp
        test_eb_environment_composition_cpp.cpp
    )

    target_link_libraries(
        bbtc_test_eb_environment_composition_cpp
        PRIVATE
            bbtc::bbtc
    )

    target_compile_features(
        bbtc_test_eb_environment_composition_cpp
        PRIVATE
            cxx_std_11
    )

    set_target_properties(
        bbtc_test_eb_environment_composition_cpp
        PROPERTIES
            CXX_EXTENSIONS OFF
    )

    add_test(
        NAME bbtc.eb_environment_composition_cpp
        COMMAND bbtc_test_eb_environment_composition_cpp
    )

        add_executable(
        bbtc_test_eb_reference_drag_builtin_cpp
        test_eb_reference_drag_builtin_cpp.cpp
    )

    target_link_libraries(
        bbtc_test_eb_reference_drag_builtin_cpp
        PRIVATE
            bbtc::bbtc
    )

    target_compile_features(
        bbtc_test_eb_reference_drag_builtin_cpp
        PRIVATE
            cxx_std_11
    )

    set_target_properties(
        bbtc_test_eb_reference_drag_builtin_cpp
        PROPERTIES
            CXX_EXTENSIONS OFF
    )

    add_test(
        NAME bbtc.eb_reference_drag_builtin_cpp
        COMMAND bbtc_test_eb_reference_drag_builtin_cpp
    )
endif()

# Experimental production A1 uses the existing public sample/status contracts.
# The default EB5.1 test baseline remains unchanged until opt-in.
if(BBTC_ENABLE_USSA76_A1)
    find_package(Threads REQUIRED)

    add_executable(
        bbtc_test_eb_ussa76_a1
        test_eb_ussa76_a1.c
    )

    target_link_libraries(
        bbtc_test_eb_ussa76_a1
        PRIVATE
            bbtc::bbtc
    )

    set_target_properties(
        bbtc_test_eb_ussa76_a1
        PROPERTIES
            C_EXTENSIONS OFF
            C_STANDARD 23
            C_STANDARD_REQUIRED ON
    )

    add_test(
        NAME bbtc.eb_ussa76_a1
        COMMAND bbtc_test_eb_ussa76_a1
    )

    add_executable(
        bbtc_test_eb_ussa76_a1_contract
        test_eb_ussa76_a1_contract.c
    )

    target_link_libraries(
        bbtc_test_eb_ussa76_a1_contract
        PRIVATE
            bbtc::bbtc
            Threads::Threads
    )

    set_target_properties(
        bbtc_test_eb_ussa76_a1_contract
        PROPERTIES
            C_EXTENSIONS OFF
            C_STANDARD 23
            C_STANDARD_REQUIRED ON
    )

    add_test(
        NAME bbtc.eb_ussa76_a1_contract
        COMMAND bbtc_test_eb_ussa76_a1_contract
    )

    add_executable(
        bbtc_test_eb_ussa76_a1_provider
        test_eb_ussa76_a1_provider.c
    )

    target_link_libraries(bbtc_test_eb_ussa76_a1_provider PRIVATE bbtc::bbtc)
    set_target_properties(bbtc_test_eb_ussa76_a1_provider PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
    )
    add_test(
        NAME bbtc.eb_ussa76_a1_provider
        COMMAND bbtc_test_eb_ussa76_a1_provider
    )

    if(CMAKE_CXX_COMPILER_LOADED)
        add_executable(
            bbtc_test_eb_ussa76_a1_provider_cpp
            test_eb_ussa76_a1_provider_cpp.cpp
        )

        target_link_libraries(bbtc_test_eb_ussa76_a1_provider_cpp PRIVATE bbtc::bbtc)
        set_target_properties(bbtc_test_eb_ussa76_a1_provider_cpp PROPERTIES
            CXX_EXTENSIONS OFF
            CXX_STANDARD 20
            CXX_STANDARD_REQUIRED ON
        )
        add_test(
            NAME bbtc.eb_ussa76_a1_provider_cpp
            COMMAND bbtc_test_eb_ussa76_a1_provider_cpp
        )
    endif()
endif()

# A2-P1 is a private kinetic-temperature-only model. Keep its test disabled
# in the default library build just as the model itself is disabled there.
if(BBTC_ENABLE_USSA76_A2_TEMPERATURE)
    add_executable(
        bbtc_test_eb_ussa76_a2_temperature
        test_eb_ussa76_a2_temperature.c
    )

    target_link_libraries(
        bbtc_test_eb_ussa76_a2_temperature
        PRIVATE
            bbtc::bbtc
    )

    set_target_properties(
        bbtc_test_eb_ussa76_a2_temperature
        PROPERTIES
            C_EXTENSIONS OFF
            C_STANDARD 23
            C_STANDARD_REQUIRED ON
    )

    add_test(
        NAME bbtc.eb_ussa76_a2_temperature
        COMMAND bbtc_test_eb_ussa76_a2_temperature
    )
endif()

# A2-P2 checks all three native families against USSA76 Table 14 and its
# definition of atomic-hydrogen availability. This is a separate opt-in test.
if(BBTC_ENABLE_USSA76_A2_SPECIES)
    add_executable(
        bbtc_test_eb_ussa76_a2_species
        test_eb_ussa76_a2_species.c
    )
    target_include_directories(
        bbtc_test_eb_ussa76_a2_species
        PRIVATE
            "${PROJECT_SOURCE_DIR}/src"
    )
    target_link_libraries(
        bbtc_test_eb_ussa76_a2_species
        PRIVATE
            bbtc::bbtc
    )
    set_target_properties(
        bbtc_test_eb_ussa76_a2_species
        PROPERTIES
            C_EXTENSIONS OFF
            C_STANDARD 23
            C_STANDARD_REQUIRED ON
    )
    add_test(
        NAME bbtc.eb_ussa76_a2_species
        COMMAND bbtc_test_eb_ussa76_a2_species
    )
endif()


# A2-P3 combines two existing independent kernels in a dedicated *result*,
# not an unsafe adaptation to the EB5.1 continuum atmosphere interface.
if(BBTC_ENABLE_USSA76_A2_RESULT)
    add_executable(
        bbtc_test_eb_ussa76_a2_result
        test_eb_ussa76_a2_result.c
    )
    target_link_libraries(bbtc_test_eb_ussa76_a2_result PRIVATE bbtc::bbtc)
    set_target_properties(bbtc_test_eb_ussa76_a2_result PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
    )
    add_test(
        NAME bbtc.eb_ussa76_a2_result
        COMMAND bbtc_test_eb_ussa76_a2_result
    )

    # C++ is only a smoke consumer of the public header; BBTC stays C23.
    if(CMAKE_CXX_COMPILER_LOADED)
        add_executable(
            bbtc_test_eb_ussa76_a2_result_cpp
            test_eb_ussa76_a2_result_cpp.cpp
        )
        target_link_libraries(bbtc_test_eb_ussa76_a2_result_cpp PRIVATE bbtc::bbtc)
        set_target_properties(bbtc_test_eb_ussa76_a2_result_cpp PROPERTIES
            CXX_EXTENSIONS OFF
            CXX_STANDARD 11
            CXX_STANDARD_REQUIRED ON
        )
        add_test(
            NAME bbtc.eb_ussa76_a2_result_cpp
            COMMAND bbtc_test_eb_ussa76_a2_result_cpp
        )
    endif()
endif()

# A2-P4a validates the exact A1-owned 86 km boundary, native nextafter
# successors, no-fallback status propagation, and inactive-record zeroing.
# This is an opt-in direct-geometry model; no EB5.1 upper provider is claimed.
if(BBTC_ENABLE_USSA76_A2_DISPATCH)
    add_executable(
        bbtc_test_eb_ussa76_a2_dispatch
        test_eb_ussa76_a2_dispatch.c
    )
    target_link_libraries(bbtc_test_eb_ussa76_a2_dispatch PRIVATE bbtc::bbtc)
    set_target_properties(bbtc_test_eb_ussa76_a2_dispatch PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
    )
    add_test(
        NAME bbtc.eb_ussa76_a2_dispatch
        COMMAND bbtc_test_eb_ussa76_a2_dispatch
    )

    if(CMAKE_CXX_COMPILER_LOADED)
        add_executable(
            bbtc_test_eb_ussa76_a2_dispatch_cpp
            test_eb_ussa76_a2_dispatch_cpp.cpp
        )
        target_link_libraries(bbtc_test_eb_ussa76_a2_dispatch_cpp PRIVATE bbtc::bbtc)
        set_target_properties(bbtc_test_eb_ussa76_a2_dispatch_cpp PROPERTIES
            CXX_EXTENSIONS OFF
            CXX_STANDARD 20
            CXX_STANDARD_REQUIRED ON
        )
        add_test(
            NAME bbtc.eb_ussa76_a2_dispatch_cpp
            COMMAND bbtc_test_eb_ussa76_a2_dispatch_cpp
        )
    endif()
endif()

# A2-P4b is an explicit spatial adapter: no new USSA76 atmospheric equations.
# Validate native projection, error ordering, exact branch selection, and the
# tagged lower/upper result; C++ verifies consumer header/linkage compatibility.
if(BBTC_ENABLE_USSA76_A2_WORLD)
    add_executable(
        bbtc_test_eb_ussa76_a2_world
        test_eb_ussa76_a2_world.c
    )
    target_link_libraries(bbtc_test_eb_ussa76_a2_world PRIVATE bbtc::bbtc)
    set_target_properties(bbtc_test_eb_ussa76_a2_world PROPERTIES
        C_EXTENSIONS OFF
        C_STANDARD 23
        C_STANDARD_REQUIRED ON
    )
    add_test(
        NAME bbtc.eb_ussa76_a2_world
        COMMAND bbtc_test_eb_ussa76_a2_world
    )

    if(CMAKE_CXX_COMPILER_LOADED)
        add_executable(
            bbtc_test_eb_ussa76_a2_world_cpp
            test_eb_ussa76_a2_world_cpp.cpp
        )
        target_link_libraries(bbtc_test_eb_ussa76_a2_world_cpp PRIVATE bbtc::bbtc)
        set_target_properties(bbtc_test_eb_ussa76_a2_world_cpp PROPERTIES
            CXX_EXTENSIONS OFF
            CXX_STANDARD 20
            CXX_STANDARD_REQUIRED ON
        )
        add_test(
            NAME bbtc.eb_ussa76_a2_world_cpp
            COMMAND bbtc_test_eb_ussa76_a2_world_cpp
        )
    endif()
endif()

# Trajectory-2: CLI smoke tests. These run the bbtc executable and check
# exit codes. Content-level verification of output is deferred to a future
# milestone; these tests catch regressions in dispatch, argument parsing,
# and library wiring at a coarse level.
#
# Note: the target name is `bbtc_cli` (OUTPUT_NAME is `bbtc`, so the
# binary is called `bbtc` at runtime). add_test's COMMAND resolves a
# CMake target name, so we must use the target name here.
if(BBTC_BUILD_CLI)
    add_test(
        NAME bbtc.cli.help
        COMMAND bbtc_cli --help
    )
    add_test(
        NAME bbtc.cli.version
        COMMAND bbtc_cli --version
    )
    add_test(
        NAME bbtc.cli.drag_help
        COMMAND bbtc_cli drag --help
    )
    add_test(
        NAME bbtc.cli.drag_list
        COMMAND bbtc_cli drag list
    )
    add_test(
        NAME bbtc.cli.drag_eval_g7
        COMMAND bbtc_cli drag eval --model G7 --mach 2.5
    )
    add_test(
        NAME bbtc.cli.drag_eval_gl_rejected
        COMMAND bbtc_cli drag eval --model GL --mach 2.5
    )
    set_tests_properties(bbtc.cli.drag_eval_gl_rejected PROPERTIES WILL_FAIL TRUE)

    add_test(
        NAME bbtc.cli.drag_view_g7
        COMMAND bbtc_cli drag view --model G7 --format csv
    )

    add_test(
        NAME bbtc.cli.trajectory_smoke
        COMMAND bbtc_cli trajectory
            --model G7 --bc 0.315
            --mass 0.01089 --diameter 0.00782
            --mv 823 --elevation-deg 5
            --max-time 5 --sample-interval 0.5
            --format csv --quiet
    )

    add_test(
        NAME bbtc.cli.trajectory_bad_model
        COMMAND bbtc_cli trajectory
            --model INVALID
            --bc 0.315
            --mass 0.01089 --diameter 0.00782
            --mv 823 --elevation-deg 5
    )
    set_tests_properties(bbtc.cli.trajectory_bad_model PROPERTIES WILL_FAIL TRUE)

    add_test(
        NAME bbtc.cli.trajectory_missing_mv
        COMMAND bbtc_cli trajectory
            --model G7 --bc 0.315
            --mass 0.01089 --diameter 0.00782
    )
    set_tests_properties(bbtc.cli.trajectory_missing_mv PROPERTIES WILL_FAIL TRUE)
endif()

# Validation-1: optional Python self-test for the independent trajectory
# reference solver. It does not require the CLI or a drag table.
if(Python3_Interpreter_FOUND)
    add_test(
        NAME bbtc.trajectory_validation_selftest
        COMMAND
            "${Python3_EXECUTABLE}"
            "${CMAKE_CURRENT_SOURCE_DIR}/../tools/validation/validate_trajectory.py"
            --self-test
    )
endif()
