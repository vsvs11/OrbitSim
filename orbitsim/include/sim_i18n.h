#ifndef SIM_I18N_H
#define SIM_I18N_H

#include <stdbool.h>

typedef enum {
    SIM_LANG_RU = 0,
    SIM_LANG_EN = 1
} SimLang;

SimLang sim_lang_get(void);
void sim_lang_set(SimLang lang);
void sim_lang_toggle(void);
bool sim_lang_is_ru(void);
const char *sim_lang_code(SimLang lang);
const char *sim_lang_display_name(SimLang lang);

#define SIM_TR(en_str, ru_str) (sim_lang_is_ru() ? (ru_str) : (en_str))

#endif /* SIM_I18N_H */
