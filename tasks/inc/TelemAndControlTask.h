/*
 * TelemAndControlTask.h
 *
 *  Created on: Jun 5, 2023
 *      Author: g0kla
 */

#ifndef TASKS_SRC_TELEMANDCONTROLTASK_H_
#define TASKS_SRC_TELEMANDCONTROLTASK_H_

extern bool allow_autosafe;
extern bool disable_telem;
extern uint16_t into_autosafe_voltage;
extern uint16_t outof_autosafe_voltage;

/*
 * Routine prototypes
 */
void TelemAndControlTask(void *pvParameters);
void tac_clear_minmax();
void tac_roll_file(char *file_name_with_path, char *folder, char *prefix);
void tac_check_auto_safe(void);

/* Test routines */
bool tac_test_wod_file();
bool tac_test_txt_file(char *dir);

#endif /* TASKS_SRC_TELEMANDCONTROLTASK_H_ */
