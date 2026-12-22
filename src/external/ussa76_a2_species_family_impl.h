/**
 * @file
 * @brief Native-precision USSA76 A2-P2 species-equation integration template.
 *
 * @details Instantiated in three translation units. Do not include directly.
 * Unlike an exponential one-scale-height approximation, this implements the
 * source's separate N2, O, O2, Ar, He, and H profiles. Mathematical quantities
 * in this file use SI units: metres, kelvins, kg/mol, and particles/m^3.
 * The source quotes molar masses in kg/kmol, and its R* in J/(kmol K);
 * division by 1000 in both makes the combination g*M/(R*T) identical.
 *
 * The first five species integrate source equations (35)-(38) in terms of
 * log-density integrals I_i, such that
 *
 *   n_i(Z) = n_i(86 km) * T(86 km)/T(Z) * exp(-I_i(Z)).
 *
 * Thus I_i' = f_i + v_i/(D_i+K), avoiding direct integration of 20-digit
 * densities and preserving positivity. N2 uses its special mean-mass equation
 * (38). O and O2 diffuse through N2; Ar and He through N2+O+O2. Above 115 km
 * K=0, so the expensive background diffusion calculations are unnecessary.
 *
 * For hydrogen the source's known reference is n_H(500 km), NOT n_H(86 km).
 * Rather than solving an ill-posed downward initial-value problem, integrate
 * the source integrating factor from 150 km:
 *
 *   B(Z) = [T(Z)/T(150 km)]^(1+alpha_H) * exp(tau(Z)),
 *   tau' = g*M_H/(R*T),   J' = phi*B(Z)/D_H(Z),
 *   n_H(Z) = [n_H(500 km)*B(500 km) + J(500 km) - J(Z)] / B(Z).
 *
 * This is algebraically equation (39) with (40). A single forward integration
 * to max(requested altitude, 500 km) supplies both needed endpoint integrals.
 * Hydrogen is not defined below 150 km, and no hydrogen is included in the
 * other five species' diffusion backgrounds; this is the source's sequential
 * approximation rather than a simultaneous six-gas transport simulation.
 */
#include "ussa76_a2_species_internal.h"
#include "ussa76_a2_temperature_internal.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __FAST_MATH__
#   error "USSA76 A2 species requires compilation without -ffast-math"
#endif

#define A2S_JOIN2(a, b) a##b
#define A2S_JOIN(a, b) A2S_JOIN2(a, b)
#define A2S_NAME(name) A2S_JOIN(name, A2S_SUFFIX)
#define A2S_FUNCTION A2S_JOIN(bbtc_eb_ussa76_a2_species_, A2S_SUFFIX)

/** @brief Names used only to index the five forward-integrated species. */
enum { A2S_N2 = 0, A2S_O = 1, A2S_O2 = 2, A2S_AR = 3, A2S_HE = 4, A2S_FIVE = 5 };

/** @brief Integrals of five density gradients plus hydrogen's integrating factor. */
typedef struct A2S_NAME(a2s_state_) {
    A2S_TYPE integral[A2S_FIVE];
    A2S_TYPE tau_h;
    A2S_TYPE j_h;
} A2S_NAME(a2s_state_);

/**
 * @brief Source constants for each of the five 86-km boundary populations.
 *
 * USSA76 Table 9 prints a helium exponent incorrectly in some reproduced
 * copies (7.5817 x 10^10). The Appendix A mixing-fraction derivation, the
 * physically consistent 86-km abundance, and independent USSA76 implementations
 * require 7.5817 x 10^14 m^-3. The adopted value is explicit here, and the
 * boundary test protects against accidental reintroduction of the typo.
 */
static const A2S_TYPE A2S_NAME(a2s_boundary_)[A2S_FIVE] = {
    A2S_LIT(1.129794e20), A2S_LIT(8.6e16), A2S_LIT(3.030898e19),
    A2S_LIT(1.351400e18), A2S_LIT(7.5817e14)
};

/** @brief Molar masses, kg/mol, source Table 3. */
static const A2S_TYPE A2S_NAME(a2s_molar_mass_)[6] = {
    A2S_LIT(0.0280134), A2S_LIT(0.01599939), A2S_LIT(0.0319988),
    A2S_LIT(0.039948), A2S_LIT(0.0040026), A2S_LIT(0.00100797)
};

/** @brief Source Table 6, a_i for i=O,O2,Ar,He; units m^-1 s^-1. */
static const A2S_TYPE A2S_NAME(a2s_diff_a_)[4] = {
    A2S_LIT(6.986e20), A2S_LIT(4.863e20),
    A2S_LIT(4.487e20), A2S_LIT(1.700e21)
};

/** @brief Source Table 6, b_i for i=O,O2,Ar,He; dimensionless. */
static const A2S_TYPE A2S_NAME(a2s_diff_b_)[4] = {
    A2S_LIT(0.750), A2S_LIT(0.750), A2S_LIT(0.870), A2S_LIT(0.691)
};

/** @brief Source Table 6, alpha_i for i=O,O2,Ar,He; dimensionless. */
static const A2S_TYPE A2S_NAME(a2s_alpha_)[4] = {
    A2S_LIT(0.0), A2S_LIT(0.0), A2S_LIT(0.0), A2S_LIT(-0.40)
};

/**
 * @brief Source Table 7, Q_i/U_i/W_i for i=O,O2,Ar,He.
 *
 * Original Q, W are km^-3; SI conversion is multiplication by 10^-9.
 * The second (lower-altitude oxygen hump) term uses q=-3.416248e-12 m^-3,
 * u=97 km, w=5.008765e-13 m^-3, and is identically zero above 97 km.
 */
static const A2S_TYPE A2S_NAME(a2s_flux_q_)[4] = {
    A2S_LIT(-5.809644e-13), A2S_LIT(1.366212e-13),
    A2S_LIT(9.434079e-14), A2S_LIT(-2.457369e-13)
};
static const A2S_TYPE A2S_NAME(a2s_flux_u_)[4] = {
    A2S_LIT(56'903.11), A2S_LIT(86'000.0),
    A2S_LIT(86'000.0), A2S_LIT(86'000.0)
};
static const A2S_TYPE A2S_NAME(a2s_flux_w_)[4] = {
    A2S_LIT(2.706240e-14), A2S_LIT(8.333333e-14),
    A2S_LIT(8.333333e-14), A2S_LIT(6.666667e-13)
};

/**
 * @brief Evaluate the source's kinetic-temperature derivative, K/m.
 *
 * The analytic derivative is required by alpha_He and alpha_H. The existing
 * A2-P1 temperature evaluator remains the source of T itself. Recomputing a
 * difference quotient would be vulnerable to cancellation and the standard's
 * tiny published coefficient mismatch at 110 km.
 */
static A2S_TYPE A2S_NAME(a2s_temperature_gradient_)(A2S_TYPE z)
{
    if (z < A2S_LIT(91'000.0))
        return A2S_LIT(0.0);
    if (z < A2S_LIT(110'000.0))
    {
        const A2S_TYPE u = (z - A2S_LIT(91'000.0)) / A2S_LIT(19'942.9);
        return A2S_LIT(76.3232) * u
             / (A2S_LIT(19'942.9) * A2S_SQRT(A2S_LIT(1.0) - u * u));
    }
    if (z < A2S_LIT(120'000.0))
        return A2S_LIT(0.012);

    const A2S_TYPE r     = A2S_LIT(6'356'766.0);
    const A2S_TYPE z0    = A2S_LIT(120'000.0);
    const A2S_TYPE ratio = (r + z0) / (r + z);
    const A2S_TYPE xi    = (z - z0) * ratio;
    return A2S_LIT(640.0)
         * A2S_LIT(0.00001875)
         * ratio
         * ratio
         * A2S_EXP(-A2S_LIT(0.00001875) * xi);
}

/**
 * @brief USSA76 equation (7): eddy diffusion K in m^2/s.
 *
 * Table 7 and equation (7b) use km: the dimensionless 400 is 20^2 km^2.
 * The function approaches zero at 115 km. We branch before the singular
 * expression so no division by zero occurs at that endpoint.
 */
static A2S_TYPE A2S_NAME(a2s_eddy_diffusion_)(A2S_TYPE z)
{
    if (z < A2S_LIT(95'000.0))
        return A2S_LIT(120.0);
    if (z >= A2S_LIT(115'000.0))
        return A2S_LIT(0.0);

    const A2S_TYPE dz_km = (z - A2S_LIT(95'000.0)) / A2S_LIT(1000.0);
    const A2S_TYPE dz2 = dz_km * dz_km;
    return A2S_LIT(120.0)
         * A2S_EXP(A2S_LIT(1.0) - A2S_LIT(400.0) / (A2S_LIT(400.0) - dz2));
}

/**
 * @brief USSA76 equation (37): empirical transport v_i/(D_i+K), 1/m.
 *
 * The source states that all non-hydrogen transport terms are neglected
 * above 150 km. The atomic-O secondary term is switched off at 97 km.
 */
static A2S_TYPE A2S_NAME(a2s_flux_)(size_t i, A2S_TYPE z)
{
    if (z > A2S_LIT(150'000.0))
        return A2S_LIT(0.0);

    const A2S_TYPE dz  = z - A2S_NAME(a2s_flux_u_)[i];
    const A2S_TYPE dz3 = dz * dz * dz;

    A2S_TYPE term = A2S_NAME(a2s_flux_q_)[i]
                  * dz * dz
                  * A2S_EXP(-A2S_NAME(a2s_flux_w_)[i] * dz3);

    if (i == 0u && z < A2S_LIT(97'000.0))
    {
        const A2S_TYPE d = A2S_LIT(97'000.0) - z;

        term += A2S_LIT(-3.416248e-12)
              * d * d
              * A2S_EXP(-A2S_LIT(5.008765e-13) * d * d * d);
    }
    return term;
}

/**
 * @brief Convert the integrated log-density factors to native populations.
 *
 * These values couple only the 86-115 km diffusion integrands and the H flux
 * integrand; above the turbopause, all five populations decouple. All state
 * transformations remain native-precision, with no double intermediates.
 */
static bool A2S_NAME(a2s_populations_)(const A2S_NAME(a2s_state_)* s,
                                       A2S_TYPE temperature,
                                       A2S_TYPE out_n[A2S_FIVE])
{
    const A2S_TYPE ratio = A2S_LIT(186.8673) / temperature;

    for (size_t i = 0u; i < A2S_FIVE; ++i)
    {
        out_n[i] = A2S_NAME(a2s_boundary_)[i] * ratio * A2S_EXP(-s->integral[i]);

        if (!isfinite(out_n[i]) || !(out_n[i] > A2S_LIT(0.0)))
            return false;
    }
    return true;
}

/**
 * @brief Return RK4 derivatives of I_i, tau_H, J_H at a given altitude.
 *
 * Equation (36) is evaluated in a numerically better-conditioned algebraic
 * form than its printed M*K/D term:
 *
 *   f_i = g/(R*T) * [(1-w)*M_i + w*M_bg] + (1-w)*alpha_i*T'/T,
 *   w = K/(D+K),  D=(a_i/n_bg)*(T/273.15)^b_i.
 *
 * It avoids overflow of M*K/D when D is very small, and it avoids evaluating
 * D at all above 115 km when K=0. The chosen background N2 for O and O2 and
 * N2+O+O2 for Ar/He is prescribed by the sequential solution in section 1.3.2.
 */
static bool A2S_NAME(a2s_derivatives_)(A2S_TYPE z,
                                       const A2S_NAME(a2s_state_)* s,
                                       bool integrate_h,
                                       A2S_TYPE t150,
                                       A2S_NAME(a2s_state_)* out)
{
    A2S_TYPE t = A2S_LIT(0.0);
    if (A2S_TEMPERATURE(z, &t) != BBTC_STATUS_SUCCESS)
        return false;

    const A2S_TYPE r         = A2S_LIT(6'356'766.0);
    const A2S_TYPE rz        = r / (r + z);
    const A2S_TYPE g         = A2S_LIT(9.80665) * rz * rz;
    const A2S_TYPE tprime    = A2S_NAME(a2s_temperature_gradient_)(z);
    const A2S_TYPE g_over_rt = g / (A2S_LIT(8.31432) * t);
    const A2S_TYPE m0        = A2S_LIT(0.0289644);

    out->integral[A2S_N2] = g_over_rt
                          * (z <= A2S_LIT(100'000.0) ? m0
                                                     : A2S_NAME(a2s_molar_mass_)[A2S_N2]);

    A2S_TYPE n[A2S_FIVE] = {0};

    if (z < A2S_LIT(115'000.0) || integrate_h)
        if (!A2S_NAME(a2s_populations_)(s, t, n))
            return false;

    const A2S_TYPE k = A2S_NAME(a2s_eddy_diffusion_)(z);

    for (size_t i = 0u; i < 4u; ++i)
    {
        const size_t species = i + 1u;
        A2S_TYPE w = A2S_LIT(0.0);
        A2S_TYPE bg_molar_mass = A2S_NAME(a2s_molar_mass_)[A2S_N2];

        if (k > A2S_LIT(0.0))
        {
            A2S_TYPE n_bg = n[A2S_N2];
            if (i >= 2u)
            {
                n_bg += n[A2S_O] + n[A2S_O2];
                bg_molar_mass = (n[A2S_N2]
                              * A2S_NAME(a2s_molar_mass_)[A2S_N2]
                              + n[A2S_O]  * A2S_NAME(a2s_molar_mass_)[A2S_O]
                              + n[A2S_O2] * A2S_NAME(a2s_molar_mass_)[A2S_O2])
                              / n_bg;
            }
            /* Source section 1.3.2: mean background mass is M0 up to
             * 100 km, including atomic oxygen. Above that, species O/O2
             * use molecular N2, and Ar/He use the three-gas average. */
            if (z <= A2S_LIT(100'000.0))
                bg_molar_mass = m0;

            const A2S_TYPE d = (A2S_NAME(a2s_diff_a_)[i] / n_bg)
                * A2S_POW(t / A2S_LIT(273.15), A2S_NAME(a2s_diff_b_)[i]);

            w = k / (d + k);
        }

        out->integral[species] = g_over_rt
                               * ((A2S_LIT(1.0) - w)
                               * A2S_NAME(a2s_molar_mass_)[species]
                               + w * bg_molar_mass)
                               + (A2S_LIT(1.0) - w) * A2S_NAME(a2s_alpha_)[i] * (tprime / t)
                               + A2S_NAME(a2s_flux_)(i, z);
    }

    out->tau_h = A2S_LIT(0.0);
    out->j_h   = A2S_LIT(0.0);
    if (integrate_h)
    {
        const A2S_TYPE total_background = n[A2S_N2]
                                        + n[A2S_O]
                                        + n[A2S_O2]
                                        + n[A2S_AR]
                                        + n[A2S_HE];

        const A2S_TYPE b = A2S_POW(t / t150, A2S_LIT(0.75)) * A2S_EXP(s->tau_h);

        /* phi/D_H = phi * n_background/a_H * (T/273.15)^(-b_H). */
        out->tau_h = g_over_rt * A2S_NAME(a2s_molar_mass_)[5];
        out->j_h   = A2S_LIT(7.2e11)
                   * total_background
                   / A2S_LIT(3.305e21)
                   * A2S_POW(t / A2S_LIT(273.15), A2S_LIT(-0.5))
                   * b;
    }

    if (!isfinite(out->tau_h) || !isfinite(out->j_h))
        return false;

    for (size_t i = 0u; i < A2S_FIVE; ++i)
        if (!isfinite(out->integral[i]))
            return false;

    return true;
}

/** @brief Apply componentwise state + factor*derivative (RK4 stage construction). */
static A2S_NAME(a2s_state_) A2S_NAME(a2s_stage_)(
    const A2S_NAME(a2s_state_)* base,
    const A2S_NAME(a2s_state_)* derivative,
    A2S_TYPE factor)
{
    A2S_NAME(a2s_state_) value = *base;
    for (size_t i = 0u; i < A2S_FIVE; ++i)
        value.integral[i] += factor * derivative->integral[i];
    value.tau_h += factor * derivative->tau_h;
    value.j_h   += factor * derivative->j_h;
    return value;
}

/**
 * @brief One fourth-order Runge-Kutta step for the seven scalar integrals.
 *
 * A step is confined to one source interval (e.g. does not straddle 100 km),
 * so the equations and coefficient definitions are unambiguous. H integration
 * is disabled for steps below 150 km, even when the endpoint is exactly 150 km.
 */
static bool A2S_NAME(a2s_step_)(A2S_TYPE z, A2S_TYPE h, A2S_TYPE t150,
                               A2S_NAME(a2s_state_)* state)
{
    const bool use_h = z >= A2S_LIT(150'000.0);

    A2S_NAME(a2s_state_) k1 = {0}, k2 = {0}, k3 = {0}, k4 = {0};
    if (!A2S_NAME(a2s_derivatives_)(z, state, use_h, t150, &k1))
        return false;

    const A2S_TYPE half = h / A2S_LIT(2.0);

    A2S_NAME(a2s_state_) stage = A2S_NAME(a2s_stage_)(state, &k1, half);
    if (!A2S_NAME(a2s_derivatives_)(z + half, &stage, use_h, t150, &k2))
        return false;

    stage = A2S_NAME(a2s_stage_)(state, &k2, half);
    if (!A2S_NAME(a2s_derivatives_)(z + half, &stage, use_h, t150, &k3))
        return false;

    stage = A2S_NAME(a2s_stage_)(state, &k3, h);
    if (!A2S_NAME(a2s_derivatives_)(z + h, &stage, use_h, t150, &k4))
        return false;

    for (size_t i = 0u; i < A2S_FIVE; ++i)
    {
        state->integral[i] += h / A2S_LIT(6.0)
            * (k1.integral[i] + A2S_LIT(2.0) * k2.integral[i]
                + A2S_LIT(2.0) * k3.integral[i] + k4.integral[i]);
    }
    state->tau_h += h / A2S_LIT(6.0) * (k1.tau_h + A2S_LIT(2.0) * k2.tau_h
                                      + A2S_LIT(2.0) * k3.tau_h + k4.tau_h);
    state->j_h += h / A2S_LIT(6.0) * (k1.j_h + A2S_LIT(2.0) * k2.j_h
                                    + A2S_LIT(2.0) * k3.j_h + k4.j_h);
    return true;
}

/**
 * @brief Evaluate one independent altitude; time-independent model.
 *
 * The integration uses <=100 m steps with hard breakpoints at 91, 95, 97,
 * 100, 110, 115, 120, 150 and 500 km, and at the requested altitude. These
 * split points prevent RK stages from improperly mixing piecewise constants.
 * Full reference-profile quadrature and convergence studies belong to A2-P3;
 * the present implementation deliberately does not claim global ULP bounds.
 */
bbtc_status_e A2S_FUNCTION(A2S_TYPE geometric_altitude_m, A2S_RESULT* out_species)
{
    if (out_species == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;
    *out_species = (A2S_RESULT){0};

    /* A2-P1 is the authority for input and fenv classification. */
    A2S_TYPE temperature_k = A2S_LIT(0.0);
    const bbtc_status_e status = A2S_TEMPERATURE(geometric_altitude_m, &temperature_k);
    if (status != BBTC_STATUS_SUCCESS)
        return status;

    if (geometric_altitude_m == A2S_LIT(86'000.0))
    {
        for (size_t i = 0u; i < A2S_FIVE; ++i)
            out_species->number_density_per_m3[i] = A2S_NAME(a2s_boundary_)[i];

        out_species->available_species_mask = 0x1fu;
        return BBTC_STATUS_SUCCESS;
    }

    A2S_TYPE t150 = A2S_LIT(0.0);
    if (geometric_altitude_m >= A2S_LIT(150'000.0)
        && A2S_TEMPERATURE(A2S_LIT(150'000.0), &t150) != BBTC_STATUS_SUCCESS)
    {
        return BBTC_STATUS_NUMERICAL_FAILURE;
    }

    static const A2S_TYPE breaks[] =
    {
        A2S_LIT(91'000.0), A2S_LIT(95'000.0), A2S_LIT(97'000.0),
        A2S_LIT(100'000.0), A2S_LIT(110'000.0), A2S_LIT(115'000.0),
        A2S_LIT(120'000.0), A2S_LIT(150'000.0), A2S_LIT(500'000.0)
    };

    A2S_NAME(a2s_state_) state        = {0};
    A2S_NAME(a2s_state_) at_requested = {0};
    A2S_NAME(a2s_state_) at_500       = {0};
    const A2S_TYPE end = geometric_altitude_m < A2S_LIT(150'000.0)
        ? geometric_altitude_m
        : (geometric_altitude_m < A2S_LIT(500'000.0)
            ? A2S_LIT(500'000.0) : geometric_altitude_m);

    A2S_TYPE z           = A2S_LIT(86'000.0);
    bool saved_requested = false;
    bool saved_500       = false;

    /* 9140 steps for a full 86-to-1000 km sweep, plus split partial steps. */
    for (unsigned iteration = 0u; z < end && iteration < 10'000u; ++iteration)
    {
        A2S_TYPE next = z + A2S_LIT(100.0);
        if (next > end)
            next = end;

        if (z < geometric_altitude_m && next > geometric_altitude_m)
            next = geometric_altitude_m;

        for (size_t i = 0u; i < sizeof(breaks) / sizeof(breaks[0]); ++i)
            if (breaks[i] > z && breaks[i] < next)
                next = breaks[i];

        if (!(next > z))
            return BBTC_STATUS_NUMERICAL_FAILURE;

        if (!A2S_NAME(a2s_step_)(z, next - z, t150, &state))
            return BBTC_STATUS_NUMERICAL_FAILURE;

        z = next;

        if (z == geometric_altitude_m)
        {
            at_requested = state;
            saved_requested = true;
        }

        if (z == A2S_LIT(500'000.0))
        {
            at_500 = state;
            saved_500 = true;
        }
    }

    if (z != end)
        return BBTC_STATUS_ITERATION_LIMIT;
    if (!saved_requested)
        return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;

    A2S_RESULT candidate = {0};
    A2S_TYPE n[A2S_FIVE] = {0};

    if (!A2S_NAME(a2s_populations_)(&at_requested, temperature_k, n))
        return BBTC_STATUS_NUMERICAL_FAILURE;

    for (size_t i = 0u; i < A2S_FIVE; ++i)
        candidate.number_density_per_m3[i] = n[i];

    candidate.available_species_mask = 0x1fu;

    if (geometric_altitude_m >= A2S_LIT(150'000.0))
    {
        if (!saved_500)
            return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;

        A2S_TYPE t500 = A2S_LIT(0.0);

        if (A2S_TEMPERATURE(A2S_LIT(500'000.0), &t500) != BBTC_STATUS_SUCCESS)
            return BBTC_STATUS_NUMERICAL_FAILURE;

        const A2S_TYPE b500 = A2S_POW(t500 / t150, A2S_LIT(0.75))
                             * A2S_EXP(at_500.tau_h);

        const A2S_TYPE bquery = A2S_POW(temperature_k / t150, A2S_LIT(0.75))
                              * A2S_EXP(at_requested.tau_h);

        const A2S_TYPE hydrogen = (A2S_LIT(8.0e10) * b500
                          + (at_500.j_h - at_requested.j_h)) / bquery;

        if (!isfinite(hydrogen) || !(hydrogen > A2S_LIT(0.0)))
            return BBTC_STATUS_NUMERICAL_FAILURE;

        candidate.number_density_per_m3[5] = hydrogen;
        candidate.available_species_mask  |= 0x20u;
    }

    *out_species = candidate;
    return BBTC_STATUS_SUCCESS;
}

#undef A2S_FUNCTION
#undef A2S_NAME
#undef A2S_JOIN
#undef A2S_JOIN2
