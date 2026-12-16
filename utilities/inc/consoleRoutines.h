/*
 * consoleRoutines.h
 *
 *  Created on: Sep 21, 2020
 *      Author: bfisher
 */

#ifndef UTILITIES_INC_CONSOLEROUTINES_H_
#define UTILITIES_INC_CONSOLEROUTINES_H_

#include "serialDriver.h"

typedef struct _commandPairs {
    const char *typedCommand;
    const char *help;
    //CommandIndex
    int indexVal;
    const char *help2;
} commandPairs;

/*
 * Use this for output from commands.
 */
typedef struct outf {
    void (*out)(struct outf *outf, const char *format, va_list va);
    void *data;
} outf;
void outp(outf *outf, const char *format, ...);
extern outf printf_outf;

void printHelp(outf *outf,
               char *search, const commandPairs *commands,
               int numberOfCommands);

#ifdef BLINKY_HARDWARE
void print8BitTemp(outf *outf, uint8_t temp8);
#endif
void DisplayTelemetry(outf *outf, uint32_t typeRequested);
void PreflightInitNow(outf *outf);

void receiveLine(COM_NUM ioCom, char *commandString, char prompt, bool echo);

char *next_token(char **str);
uint16_t parseNumber(char **str);
uint32_t parseNumber32(char **str);

/*
 * Number parsing routines.  These return -1 for no token, -2 for
 * an invalid number, -3 for out of range number, or 0 for success.
 */
int parse_uint8(char **str, uint8_t *num, int base);
int parse_uint16(char **str, uint16_t *num, int base);
int parse_uint32(char **str, uint32_t *num, int base);
int parse_freq(char **str, uint32_t *num);
int parse_bool(char **str, bool *val);
int parse_uint16_range(char **str, uint16_t *num1, uint16 *num2, int base);

void printID(outf *outf);

#define COM_STRING_SIZE 128

#endif /* UTILITIES_INC_CONSOLEROUTINES_H_ */
