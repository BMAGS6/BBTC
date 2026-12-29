/**
 * @file external_ballistics.h
 * @brief Umbrella header for BBTC's public external-ballistics API.
 *
 * This header intentionally exposes only external-ballistics facilities that
 * have reached a reviewed public contract: the EB0 mathematical/state/provider
 * foundation, EB1 inertial-vacuum propagation, EB2.1 projectile-relative-air
 * derived-flow evaluation, EB2.2 constant-coefficient drag force, EB2.3
 * inertial constant-drag derivative-provider composition, EB3.1 body-frame
 * relative-air kinematics, EB3.2 aerodynamic-angle kinematics, EB3.3 basic
 * axisymmetric aerodynamic-coefficient evaluation, EB3.4 dimensional
 * attitude-dependent aerodynamic force/moment construction, the EB3.5
 * generic aerodynamic-coefficient provider boundary, the BBTC-owned EB3.3
 * basic-model provider adapter, EB3.5 full inertial aerodynamic derivative
 * composition, EB4.1 dimensionless body-rate kinematics, and the EB4.2
 * body-rate aerodynamic-coefficient provider boundary plus legacy-provider
 * adapter, the EB4.3 baseline body-axis rotational-damping contribution model,
 * EB4.4 ordered rate-aware coefficient composition, and the EB4.5 complete
 * rate-aware inertial aerodynamic derivative composition. Non-inertial
 * reference-frame acceleration remains a later checkpoint.
 * Drag-1b3c adds the immutable attributed built-in reference Cd(Mach)
 * datasets (reference_drag_builtin.h) for the nine historical Cd/Mach
 * models; GL remains unavailable and is not a Cd(Mach) curve.
 */

#ifndef BBTC_EXTERNAL_BALLISTICS_H
#define BBTC_EXTERNAL_BALLISTICS_H

#include <bbtc/external_ballistics/aerodynamic_angles.h>
#include <bbtc/external_ballistics/aerodynamic_coefficients.h>
#include <bbtc/external_ballistics/aerodynamic_coefficient_provider.h>
#include <bbtc/external_ballistics/body_rate_aerodynamic_coefficient_provider.h>
#include <bbtc/external_ballistics/body_rate_aerodynamic_coefficient_composition.h>
#include <bbtc/external_ballistics/aerodynamic_force_moment.h>
#include <bbtc/external_ballistics/baseline_rotational_damping_model.h>
#include <bbtc/external_ballistics/basic_aerodynamic_model.h>
#include <bbtc/external_ballistics/basic_aerodynamic_model_provider.h>
#include <bbtc/external_ballistics/body_relative_air.h>
#include <bbtc/external_ballistics/constant_drag.h>
#include <bbtc/external_ballistics/dimensionless_body_rates.h>
#include <bbtc/external_ballistics/environment.h>
#include <bbtc/external_ballistics/environment_provider.h>
#include <bbtc/external_ballistics/atmosphere_sample.h>
#include <bbtc/external_ballistics/atmosphere_provider.h>
#include <bbtc/external_ballistics/wind_provider.h>
#include <bbtc/external_ballistics/environment_composition.h>
#include <bbtc/external_ballistics/force_moment.h>
#include <bbtc/external_ballistics/inertial_aerodynamic_provider.h>
#include <bbtc/external_ballistics/rate_aware_inertial_aerodynamic_provider.h>
#include <bbtc/external_ballistics/inertial_constant_drag_provider.h>
#include <bbtc/external_ballistics/inertial_vacuum.h>
#include <bbtc/external_ballistics/inertial_vacuum_provider.h>
#include <bbtc/external_ballistics/integrator.h>
#include <bbtc/external_ballistics/projectile.h>
#include <bbtc/external_ballistics/quaternion.h>
#include <bbtc/external_ballistics/reference_frame.h>
#include <bbtc/external_ballistics/reference_frame_provider.h>
#include <bbtc/external_ballistics/reference_drag_catalog.h>
#include <bbtc/external_ballistics/reference_drag_cd_table.h>
#include <bbtc/external_ballistics/reference_drag_builtin.h>
#include <bbtc/external_ballistics/reference_drag_provider.h>
#include <bbtc/external_ballistics/trajectory.h>
#include <bbtc/external_ballistics/trajectory_export.h>
#include <bbtc/external_ballistics/relative_air.h>
#include <bbtc/external_ballistics/state.h>
#include <bbtc/external_ballistics/state_derivative.h>
#include <bbtc/external_ballistics/state_derivative_provider.h>
#include <bbtc/external_ballistics/vector.h>

#endif /* BBTC_EXTERNAL_BALLISTICS_H */
