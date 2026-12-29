/**
 * @file test_eb_reference_drag_provider.c
 * @brief Drag-1b4 unit tests: config validation, callback, form factor.
 *
 * Tests the reference-drag provider at its own boundary. The provider is
 * called either through its bind+callback function pointer (which is what
 * the EB3.5 dispatcher invokes) or directly through the form-factor
 * helper. Full composition through EB3.5 inertial_aerodynamic_provider is
 * tested separately in test_eb_reference_drag_provider_integration.c.
 */
#include <bbtc/external_ballistics/reference_drag_provider.h>
#include <bbtc/external_ballistics/reference_drag_builtin.h>
#include <bbtc/external_ballistics/aerodynamic_angles.h>
#include <bbtc/external_ballistics/aerodynamic_coefficient_provider.h>

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define REQUIRE(EXPR)                                                       \
    do                                                                      \
    {                                                                       \
        if (!(EXPR))                                                        \
        {                                                                   \
            fprintf(stderr, "%s:%d: %s failed\n",                           \
                    __FILE__, __LINE__, #EXPR);                             \
            return 0;                                                       \
        }                                                                   \
    } while (0)


static int test_config_validate_double(void)
{
    bbtc_eb_reference_drag_provider_config_double_t cfg =
    {
        .model = BBTC_EB_REFERENCE_DRAG_G1,
        .form_factor = 1.0
    };

    /* Valid config. */
    REQUIRE(bbtc_eb_reference_drag_provider_config_validate_double(&cfg)
            == BBTC_STATUS_SUCCESS);

    /* Every qualified Cd/Mach model is accepted. */
    static const bbtc_eb_reference_drag_model_e qualified[] =
    {
        BBTC_EB_REFERENCE_DRAG_G1, BBTC_EB_REFERENCE_DRAG_G2,
        BBTC_EB_REFERENCE_DRAG_G5, BBTC_EB_REFERENCE_DRAG_G6,
        BBTC_EB_REFERENCE_DRAG_G7, BBTC_EB_REFERENCE_DRAG_G8,
        BBTC_EB_REFERENCE_DRAG_GI, BBTC_EB_REFERENCE_DRAG_GS,
        BBTC_EB_REFERENCE_DRAG_RA4
    };
    for (size_t i = 0; i < sizeof(qualified) / sizeof(qualified[0]); ++i)
    {
        cfg.model = qualified[i];
        REQUIRE(bbtc_eb_reference_drag_provider_config_validate_double(&cfg)
                == BBTC_STATUS_SUCCESS);
    }

    /* GL is rejected. */
    cfg.model = BBTC_EB_REFERENCE_DRAG_GL;
    REQUIRE(bbtc_eb_reference_drag_provider_config_validate_double(&cfg)
            == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION);

    /* Unknown enum is rejected. */
    cfg.model = (bbtc_eb_reference_drag_model_e)99;
    REQUIRE(bbtc_eb_reference_drag_provider_config_validate_double(&cfg)
            == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION);

    /* Valid model, NaN form factor. */
    cfg.model = BBTC_EB_REFERENCE_DRAG_G1;
    cfg.form_factor = NAN;
    REQUIRE(bbtc_eb_reference_drag_provider_config_validate_double(&cfg)
            == BBTC_STATUS_NAN_INPUT);

    /* Infinity form factor. */
    cfg.form_factor = INFINITY;
    REQUIRE(bbtc_eb_reference_drag_provider_config_validate_double(&cfg)
            == BBTC_STATUS_NONFINITE_INPUT);

    cfg.form_factor = -INFINITY;
    REQUIRE(bbtc_eb_reference_drag_provider_config_validate_double(&cfg)
            == BBTC_STATUS_NONFINITE_INPUT);

    /* Zero and negative form factor. */
    cfg.form_factor = 0.0;
    REQUIRE(bbtc_eb_reference_drag_provider_config_validate_double(&cfg)
            == BBTC_STATUS_OUTSIDE_DOMAIN);

    cfg.form_factor = -1.0;
    REQUIRE(bbtc_eb_reference_drag_provider_config_validate_double(&cfg)
            == BBTC_STATUS_OUTSIDE_DOMAIN);

    /* Null config. */
    REQUIRE(bbtc_eb_reference_drag_provider_config_validate_double(NULL)
            == BBTC_STATUS_INVALID_ARGUMENT);

    /* Precedence: bad model outranks bad form factor. */
    cfg.model = BBTC_EB_REFERENCE_DRAG_GL;
    cfg.form_factor = NAN;
    REQUIRE(bbtc_eb_reference_drag_provider_config_validate_double(&cfg)
            == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION);

    return 1;
}


static int test_bind_double(void)
{
    bbtc_eb_reference_drag_provider_config_double_t cfg =
    {
        .model = BBTC_EB_REFERENCE_DRAG_G1,
        .form_factor = 1.0
    };
    bbtc_eb_aerodynamic_coefficient_provider_double_t provider = {0};

    /* Successful bind. */
    REQUIRE(bbtc_eb_reference_drag_provider_bind_double(&cfg, &provider)
            == BBTC_STATUS_SUCCESS);
    REQUIRE(provider.evaluate != NULL);
    REQUIRE(provider.context == &cfg);

    /* Fail-closed: on bind error, provider is left all-null even if it
     * previously held valid values. */
    bbtc_eb_aerodynamic_coefficient_provider_double_t dirty;
    dirty.evaluate = (bbtc_status_e (*)(const void*, double,
        const bbtc_eb_aerodynamic_angles_double_t*,
        bbtc_eb_aerodynamic_coefficient_result_double_t*))&test_bind_double;
    dirty.context = (void*)&cfg;

    cfg.model = BBTC_EB_REFERENCE_DRAG_GL;
    REQUIRE(bbtc_eb_reference_drag_provider_bind_double(&cfg, &dirty)
            == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION);
    REQUIRE(dirty.evaluate == NULL);
    REQUIRE(dirty.context == NULL);

    /* Null provider. */
    cfg.model = BBTC_EB_REFERENCE_DRAG_G1;
    REQUIRE(bbtc_eb_reference_drag_provider_bind_double(&cfg, NULL)
            == BBTC_STATUS_INVALID_ARGUMENT);

    /* Null config. */
    REQUIRE(bbtc_eb_reference_drag_provider_bind_double(NULL, &provider)
            == BBTC_STATUS_INVALID_ARGUMENT);

    return 1;
}


static int test_callback_double(void)
{
    /* Compare the callback against the direct built-in evaluation.
     * This verifies the callback is a thin wrap, not a parallel path. */
    bbtc_eb_reference_drag_provider_config_double_t cfg =
    {
        .model = BBTC_EB_REFERENCE_DRAG_G7,
        .form_factor = 1.0
    };
    bbtc_eb_aerodynamic_coefficient_provider_double_t provider = {0};
    REQUIRE(bbtc_eb_reference_drag_provider_bind_double(&cfg, &provider)
            == BBTC_STATUS_SUCCESS);

    bbtc_eb_aerodynamic_angles_double_t angles = { 0.0, 0.0 };
    bbtc_eb_aerodynamic_coefficient_result_double_t result = {0};

    const double mach = 2.5;
    REQUIRE(provider.evaluate(provider.context, mach, &angles, &result)
            == BBTC_STATUS_SUCCESS);

    double cd_direct = 0.0;
    REQUIRE(bbtc_eb_reference_drag_builtin_evaluate_double(
        BBTC_EB_REFERENCE_DRAG_G7, mach, &cd_direct)
        == BBTC_STATUS_SUCCESS);

    /* Coefficient shape: -Cd on X, exact zero elsewhere. */
    REQUIRE(result.coefficients.force_x_coefficient == -cd_direct);
    REQUIRE(result.coefficients.force_y_coefficient == 0.0);
    REQUIRE(result.coefficients.force_z_coefficient == 0.0);
    REQUIRE(result.coefficients.roll_moment_coefficient == 0.0);
    REQUIRE(result.coefficients.pitch_moment_coefficient == 0.0);
    REQUIRE(result.coefficients.yaw_moment_coefficient == 0.0);

    /* Zero angles -> NONE_REPORTED. */
    REQUIRE(result.applicability_flags == BBTC_APPLICABILITY_NONE_REPORTED);

    /* Nonzero angle of attack -> REQUESTED_EFFECT_APPROXIMATED. */
    angles.angle_of_attack_rad = 0.01;
    REQUIRE(provider.evaluate(provider.context, mach, &angles, &result)
            == BBTC_STATUS_SUCCESS);
    REQUIRE(result.applicability_flags
            == BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED);

    /* Nonzero sideslip -> REQUESTED_EFFECT_APPROXIMATED. */
    angles.angle_of_attack_rad = 0.0;
    angles.sideslip_angle_rad = 0.01;
    REQUIRE(provider.evaluate(provider.context, mach, &angles, &result)
            == BBTC_STATUS_SUCCESS);
    REQUIRE(result.applicability_flags
            == BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED);

    /* Form factor multiplies through exactly. */
    angles.sideslip_angle_rad = 0.0;
    cfg.form_factor = 2.0;
    REQUIRE(provider.evaluate(provider.context, mach, &angles, &result)
            == BBTC_STATUS_SUCCESS);
    REQUIRE(result.coefficients.force_x_coefficient == -2.0 * cd_direct);

    /* Out-of-domain Mach leaves result zeroed (adapter contract). */
    cfg.form_factor = 1.0;
    result.coefficients.force_x_coefficient = 42.0;
    result.applicability_flags = 42ULL;
    REQUIRE(provider.evaluate(provider.context, 6.0, &angles, &result)
            == BBTC_STATUS_OUTSIDE_DOMAIN);
    REQUIRE(result.coefficients.force_x_coefficient == 0.0);
    REQUIRE(result.applicability_flags == 0ULL);

    /* Null out_result, null angles, null context. */
    REQUIRE(provider.evaluate(provider.context, mach, &angles, NULL)
            == BBTC_STATUS_INVALID_ARGUMENT);
    REQUIRE(provider.evaluate(provider.context, mach, NULL, &result)
            == BBTC_STATUS_INVALID_ARGUMENT);
    REQUIRE(provider.evaluate(NULL, mach, &angles, &result)
            == BBTC_STATUS_INVALID_ARGUMENT);

    return 1;
}


static int test_form_factor_double(void)
{
    double i = 0.0;

    /* i = SD / BC. Example: SD = 0.15, BC = 0.25 -> i = 0.6. */
    REQUIRE(bbtc_eb_reference_drag_form_factor_double(0.15, 0.25, &i)
            == BBTC_STATUS_SUCCESS);
    REQUIRE(i == 0.6);

    /* Under-unity form factor: SD < BC. */
    REQUIRE(bbtc_eb_reference_drag_form_factor_double(0.10, 0.25, &i)
            == BBTC_STATUS_SUCCESS);
    REQUIRE(i == 0.4);

    /* Over-unity form factor: SD > BC. */
    REQUIRE(bbtc_eb_reference_drag_form_factor_double(0.30, 0.25, &i)
            == BBTC_STATUS_SUCCESS);
    REQUIRE(i == 1.2);

    /* Transactional output: poisons survive error. */
    i = 99.0;
    REQUIRE(bbtc_eb_reference_drag_form_factor_double(0.15, 0.0, &i)
            == BBTC_STATUS_OUTSIDE_DOMAIN);
    REQUIRE(i == 0.0 && !signbit(i));

    i = 99.0;
    REQUIRE(bbtc_eb_reference_drag_form_factor_double(0.15, -0.25, &i)
            == BBTC_STATUS_OUTSIDE_DOMAIN);
    REQUIRE(i == 0.0 && !signbit(i));

    i = 99.0;
    REQUIRE(bbtc_eb_reference_drag_form_factor_double(0.0, 0.25, &i)
            == BBTC_STATUS_OUTSIDE_DOMAIN);
    REQUIRE(i == 0.0 && !signbit(i));

    i = 99.0;
    REQUIRE(bbtc_eb_reference_drag_form_factor_double(0.15, NAN, &i)
            == BBTC_STATUS_NAN_INPUT);
    REQUIRE(i == 0.0 && !signbit(i));

    i = 99.0;
    REQUIRE(bbtc_eb_reference_drag_form_factor_double(NAN, 0.25, &i)
            == BBTC_STATUS_NAN_INPUT);
    REQUIRE(i == 0.0 && !signbit(i));

    i = 99.0;
    REQUIRE(bbtc_eb_reference_drag_form_factor_double(0.15, INFINITY, &i)
            == BBTC_STATUS_NONFINITE_INPUT);
    REQUIRE(i == 0.0 && !signbit(i));

    /* Null output. */
    REQUIRE(bbtc_eb_reference_drag_form_factor_double(0.15, 0.25, NULL)
            == BBTC_STATUS_INVALID_ARGUMENT);

    return 1;
}


static int test_tri_precision_smoke(void)
{
    /* Minimal tri-precision smoke: bind, call, and form factor must
     * produce success and positive outputs for each native family. */
    bbtc_eb_aerodynamic_angles_float_t fa = { 0.0f, 0.0f };
    bbtc_eb_reference_drag_provider_config_float_t fcfg =
    {
        .model = BBTC_EB_REFERENCE_DRAG_G1,
        .form_factor = 1.0f
    };
    bbtc_eb_aerodynamic_coefficient_provider_float_t fp = {0};
    bbtc_eb_aerodynamic_coefficient_result_float_t fres = {0};
    REQUIRE(bbtc_eb_reference_drag_provider_bind_float(&fcfg, &fp)
            == BBTC_STATUS_SUCCESS);
    REQUIRE(fp.evaluate(fp.context, 1.0f, &fa, &fres)
            == BBTC_STATUS_SUCCESS);
    REQUIRE(fres.coefficients.force_x_coefficient < 0.0f);

    bbtc_eb_aerodynamic_angles_long_double_t la = { 0.0L, 0.0L };
    bbtc_eb_reference_drag_provider_config_long_double_t lcfg =
    {
        .model = BBTC_EB_REFERENCE_DRAG_G1,
        .form_factor = 1.0L
    };
    bbtc_eb_aerodynamic_coefficient_provider_long_double_t lp = {0};
    bbtc_eb_aerodynamic_coefficient_result_long_double_t lres = {0};
    REQUIRE(bbtc_eb_reference_drag_provider_bind_long_double(&lcfg, &lp)
            == BBTC_STATUS_SUCCESS);
    REQUIRE(lp.evaluate(lp.context, 1.0L, &la, &lres)
            == BBTC_STATUS_SUCCESS);
    REQUIRE(lres.coefficients.force_x_coefficient < 0.0L);

    float fi = 0.0f;
    REQUIRE(bbtc_eb_reference_drag_form_factor_float(0.15f, 0.25f, &fi)
            == BBTC_STATUS_SUCCESS);
    REQUIRE(fi == 0.6f);

    long double li = 0.0L;
    REQUIRE(bbtc_eb_reference_drag_form_factor_long_double(0.15L, 0.25L, &li)
            == BBTC_STATUS_SUCCESS);
    REQUIRE(li == 0.6L);

    return 1;
}


int main(void)
{
    if (!test_config_validate_double()) return EXIT_FAILURE;
    if (!test_bind_double()) return EXIT_FAILURE;
    if (!test_callback_double()) return EXIT_FAILURE;
    if (!test_form_factor_double()) return EXIT_FAILURE;
    if (!test_tri_precision_smoke()) return EXIT_FAILURE;

    return EXIT_SUCCESS;
}
