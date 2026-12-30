/*
 * pacsat.h
 *
 *  Created on: Feb 26, 2019
 *      Author: burns
 *
 *      This file includes header files and contains overall definitions that are used throughout the rt-ihu code.
 *      Note that configuration information is in config.h, not here.
 *
 */

#ifndef PACSAT_H_
#define PACSAT_H_
#include <stdarg.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "printf.h" //Get the tiny printf stuff
#define TRUE true
#define FALSE false
#include "config.h"
#include "watchdogSupport.h"
#include "gpioDriver.h"

/* These are defined in  */
#define EXIT_SUCCESS 0
#define EXIT_FAILURE 1

/* GLOBAL VARIABLE DECLARATIONS - these are then defined in main.c or where they are first used
 * Declare the queues that are available to all tasks */
extern QueueHandle_t xRxPacketQueue; // This queue holds packets that have just been received and need to be processed by the Ax25Task / Data Link State Machine
extern QueueHandle_t xRxEventQueue; // This queue holds events that need to be processed by the Ax25Task / Data Link State Machine
extern QueueHandle_t xPbPacketQueue; // This holds packets that need to be processed by the Pacsat Broadcast task
extern QueueHandle_t xUplinkEventQueue; // This queue holds events/packets that need to be processed by the Uplink Task / State Machine
extern QueueHandle_t xTxPacketQueue; // This queue holds packets that are going to be transmitted
extern QueueHandle_t xIFrameQueue[NUM_RX_CHANNELS]; // Queue of frames to be transmitted

extern uint8_t spacecraftMode;
extern uint8_t lastSpacecraftMode;

/* Let's skip stdio which has a lot of stuff and just define printf */
extern int printf(const char *fmt, ...);
extern int sprintf(char* str, const char *fmt, ...);

#define VOID ((void *)0)

/* Some temporary declarations to avoid errors till we remove the calls */
/*
 * For PacSat, these are just filler routines at first to allow it to compile.  We probably
 * don't need at least some of this
 */
bool CreateHeader(int x,void *y);
bool CreatePayload(int x, void *y);

/* Stack info for a task. */
int get_stack_usage(unsigned int tsk, const char ** const name,
                    uint32_t *size, uint32_t *usage);

/* Is the time in the current clock valid? */
extern bool time_valid;

extern bool monitorTxPackets, monitorRxPackets, monitorRSSI, monitor_raw;

extern bool JustReleasedFromBooster;

/* Idle measurement counters. */
#define NUM_IDLE_COUNTERS 10
/* Current idle counter, incremented in idle callback in main.c. */
extern volatile uint32_t idle_counter;
/* Last 10 idle counts, taken once a second. */
extern volatile uint32_t idle_counters[NUM_IDLE_COUNTERS];
/* Last idle count, updates once a second. */
extern uint32_t last_idle_time;
#ifdef DEBUG
/* Measured count for 1 second with nothing running. */
extern uint32_t base_idle_time;
#endif

/* Count of RAM ECC errors. */
extern volatile uint32_t ram_ecc_errors;

#endif /* PACSAT_H_ */
