/** @file @brief Native-float USSA76 A2 upper result composition. */
#define A2R_SUFFIX float
#define A2R_TYPE float
#define A2R_SAMPLE bbtc_eb_ussa76_a2_sample_float_t
#define A2R_SPECIES bbtc_eb_ussa76_a2_species_float_t
#define A2R_LIT(x) x##f
#define A2R_TEMPERATURE bbtc_eb_ussa76_a2_temperature_float
#define A2R_NUMBER_DENSITIES bbtc_eb_ussa76_a2_species_float
#include "ussa76_a2_result_family_impl.h"
