/** @file @brief Native-long-double neutral-species integration for USSA76 A2-P2. */
#define A2S_TYPE long double
#define A2S_SUFFIX long_double
#define A2S_RESULT bbtc_eb_ussa76_a2_species_long_double_t
#define A2S_LIT(x) x##L
#define A2S_EXP expl
#define A2S_POW powl
#define A2S_SQRT sqrtl
#define A2S_TEMPERATURE bbtc_eb_ussa76_a2_temperature_long_double
#include "ussa76_a2_species_family_impl.h"
