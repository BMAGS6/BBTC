/** @file @brief Native-float neutral-species integration for USSA76 A2-P2. */
#define A2S_TYPE float
#define A2S_SUFFIX float
#define A2S_RESULT bbtc_eb_ussa76_a2_species_float_t
#define A2S_LIT(x) x##f
#define A2S_EXP expf
#define A2S_POW powf
#define A2S_SQRT sqrtf
#define A2S_TEMPERATURE bbtc_eb_ussa76_a2_temperature_float
#include "ussa76_a2_species_family_impl.h"
