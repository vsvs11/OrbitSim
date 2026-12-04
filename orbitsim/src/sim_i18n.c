#include "sim_i18n.h"

static SimLang g_sim_lang = SIM_LANG_RU;

SimLang sim_lang_get(void) {
    return g_sim_lang;
}

void sim_lang_set(SimLang lang) {
    g_sim_lang = (lang == SIM_LANG_EN) ? SIM_LANG_EN : SIM_LANG_RU;
}

void sim_lang_toggle(void) {
    g_sim_lang = (g_sim_lang == SIM_LANG_RU) ? SIM_LANG_EN : SIM_LANG_RU;
}

bool sim_lang_is_ru(void) {
    return (g_sim_lang == SIM_LANG_RU);
}

const char *sim_lang_code(SimLang lang) {
    return (lang == SIM_LANG_EN) ? "en" : "ru";
}

const char *sim_lang_display_name(SimLang lang) {
    return (lang == SIM_LANG_EN) ? "ENGLISH" : "РУССКИЙ";
}
