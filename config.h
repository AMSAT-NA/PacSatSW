/*
 * config.h
 *
 *  Created on: Feb 26, 2019
 *      Author: burns
 *
 *      All configuration info is here.  For example task stack sizes, timer values, etc.
 *      If you want to change the way the software behaves, come here.
 *
 */

#ifndef CONFIG_H_
#define CONFIG_H_

#include <stdint.h>
#include <stdbool.h>
#include <loader_config.h>

/*
 * Set LAUNCHPAD_HARDWARE if this will run on the launchpad with the
 * booster board rather than on blinky.  You must also copy in the hcg
 * files from the PacSatHardware project.  See the instructions in the
 * README file of PacSatHardware.
 */
//#define LAUNCHPAD_HARDWARE
//#define BLINKY_HARDWARE
#define AFSK_HARDWARE

// Version 3 board or later, you must also define AFSK_HARDWARE if you
// define this.
#define AFSK_HARDWARE3

#define PACSAT_NUMBER "0" // This PacSat number is only used in the PACSAT_FW_VERSION_STRING below.

/*
 * Defining ENGINEERING_MODEL changes the version number below, but
 * only if UNDEFINE_BEFORE_FLIGHT has been undefined.
 */
//#define ENGINEERING_MODEL

/*
 * UNDEFINE BEFORE FLIGHT is used to surround any test or temporary
 * code that we never want to fly.  For example test routines or debug
 * routines.  Use this for any code that is not needed and may contain
 * bugs that could crash the spacecraft.
 */
#define UNDEFINE_BEFORE_FLIGHT

#if defined(UNDEFINE_BEFORE_FLIGHT)
/* DEBUG is mainly used to toggle the printing of debug statements to the console but it can also surround
 * other code that is only used in debugging. */
#define DEBUG

/*
 * Defining WATCHDOG_ENABLE turns on the watchdog.  A watchdog routine
 * then runs to reset the hardware watchdog periodically.  It also
 * waits for all of the tasks to confirm they are still running.  If
 * any tasks fail to report then it does not reset the hardware
 * watchdog and we are rebooted.  If you enable this and get resets in
 * a loop then make sure all tasks are setup to report into the
 * watchdog periodically.
 */
//#define WATCHDOG_ENABLE

/* */
#define SOFTWARE_TYPE "X" // Always X if undefine_before_flight is on.  Do not change this one
#elif defined(ENGINEERING_MODEL)
#define WATCHDOG_ENABLE
#    define SOFTWARE_TYPE "E"
#else // UNDEFINE_BEFORE_FLIGHT
#define WATCHDOG_ENABLE
#   define SOFTWARE_TYPE "V"
#endif  // UNDEFINE_BEFORE_FLIGHT

#define VERSION "3a" /*Exactly 2 characters will show in the diagnostic downlink*/
#define PACSAT_FW_VERSION_STRING SOFTWARE_TYPE PACSAT_NUMBER "." VERSION

/* This specifies how many MRAM chips there are */
#define PACSAT_MAX_MRAMS 4

/* Define the I/O for printing and connecting via the console */
#ifdef LAUNCHPAD_HARDWARE
#define PRINTF_COM COM2
#else
#define PRINTF_COM COM1
#endif
#define COM1_BAUD 38400
#define COM2_BAUD 38400
#ifdef DEBUG
#define DEBUG_PRINT
#endif

/* Debug print is automatically enabled above when DEBUG is defined.  This is where we setup what debug_print
 * means when DEBUG is on or off */
#ifdef DEBUG_PRINT
#define debug_print(...) printf(__VA_ARGS__)
#else
#define debug_print(...)
#endif

/* If TRACE_PB is defined then we print debug statements throughout the Pacsat Broadcast task.  This is verbose
 * and only useful for debugging errors. Turn off when debugging is complete */
//#define TRACE_PB
#ifdef TRACE_PB
#define trace_pb(...) printf(__VA_ARGS__)
#else
#define trace_pb(...)
#endif

/* If TRACE_AX25_DL is defined then we print debug statements throughout the AX25 Data Link state machine.
 * This is verbose and only useful for debugging errors. Turn off when debugging is complete */
//#define TRACE_AX25_DL
#ifdef TRACE_AX25_DL
#define trace_dl(...) printf(__VA_ARGS__)
#else
#define trace_dl(...)
#endif

/* If TRACE_FTL0 is defined then we print debug statements throughout the Pacsat Uplink task.  This is verbose
 * and only useful for debugging errors. Turn off when debugging is complete */
//#define TRACE_FTL0
#ifdef TRACE_FTL0
#define trace_ftl0(...) printf(__VA_ARGS__)
#else
#define trace_ftl0(...)
#endif

/*
 * Lots of time definitions.  These are put into RTOS time "speak" and can then be used in wait calls and
 * timers.
 */

#define MILLISECONDS(HowMany) ((portTickType)(HowMany))
#define CENTISECONDS(HowMany) ((portTickType)((HowMany)*(10/portTICK_RATE_MS))) /* A Centisecond is 10 milliseconds */
#define SECONDS(HowMany) ((portTickType)((HowMany)*(1000/portTICK_RATE_MS)))
#define MINUTES(HowMany) SECONDS(60*(HowMany))
#define HOURS(HowMany) SECONDS(3600*(HowMany))

#define NO_TIMEOUT ((portTickType)0)
#define SHORT_WAIT_TIME SECONDS(2)
#define WATCHDOG_SHORT_WAIT_TIME SECONDS(5)
#define WATCHDOG_MAX_WAIT_TIME SECONDS(5)
#define I2C_TIMEOUT CENTISECONDS(150)
#define SPI_USER_TIMEOUT SECONDS(20) /*Fully expect a w/d timeout here */
#define SPI_MRAM_RETRIES 3
#define COORD_STATUS_TIMER SECONDS(5)
#define RETRY_TIMEOUT CENTISECONDS(50) /* If something feils we want to retry in 1/2 second*/
#define ANTENNA_DEPLOY_WAIT_TIME SECONDS(5)  /* Burn wires run for 5 seconds */

#define CLOCK_MIN_UNIX_SECS 1691675756   // 10 Aug 2023 because that is when I wrote this line

/*
 * For authenticated software commands the command will include a timestamp.  The timestamp is intended to
 * be the LAST SATELLITE TIME that the command will be accepted.  But we don't want it to be forever, so
 * MAX_AHEAD is the maximum number of seconds ahead of the satellite time that will be accepted.  MAX_BEFORE
 * is the maximum number of seconds behind the satellite time accepted.
 */
#define SECONDS_AUTHENTICATION_MAX_BEHIND 0
#define SECONDS_AUTHENTICATION_MAX_AHEAD 300

/*
 * PACSAT Constants - these are configuration values for Pacsat
 */

/* If you wish to transmit beyond the test bench then these need to be updated with a valid callsign
 * In theory we could put these in MRAM and have a command to set them, but the Flight Unit should probably
 * have these stored permanently in flash */
#define BBS_CALLSIGN "PACSAT-12"
#define BROADCAST_CALLSIGN "PACSAT-11"
#define DIGI_CALLSIGN "PACSAT-1"

/* PB Destination callsigns.  Listed here so all callsigns are in the same place.
 * These are used as the destination callsign for various UI packets.  The ground station
 * uses these to determine the type of packet that is received */
#define PBLIST "PBLIST" // destination for PB Status when open
#define PBFULL "PBFULL" // destination for PB status when list is full
#define PBSHUT "PBSHUT" // destination for PB status when it is closed
#define QST "QST-1" // destination for broadcast dir and file frames
#define STATUS "STATUS" // destination for status frames
#define BSTAT "BSTAT" // destination for broadcast status frames
#define BBSTAT "BBSTAT" // destination for bbs status frames
#define TIME "TIME-1" // destination for time frames

/* Telemetry destination callsigns.  Note that the callsign can be updated to TLMPx where
 * x is a telemetry frame type. */
#define TLMP1 "TLM" // destination for telemetry frames type 1
#define TLMP2 "MAX" // destination for telemetry frames type 2
#define TLMP3 "MIN" // destination for telemetry frames type 3
#define TLMP5 "TLMP5" // destination for telemetry frames type 1
#define TLMP_ERROR "ERROR" // destination for telemetry frames type 1

/* Here we define the number of transmitters and receivers. */
#ifdef LAUNCHPAD_HARDWARE
#define NUM_TX_CHANNELS 1 // The number of transmitters we have
#define NUM_RX_CHANNELS 1 // The number of receivers we have
#else
#define NUM_TX_CHANNELS 1 // The number of transmitters we have
#define NUM_RX_CHANNELS 4 // The number of receivers we have
#endif

/*
 * NOTE - If the number of channels goes above 5, then the values in
 * MRAMMap.h that hold channel information must change.
 */

#define FIRST_RX_CHANNEL 0
#define LAST_RX_CHANNEL (FIRST_RX_CHANNEL + NUM_RX_CHANNELS - 1)
#define FIRST_TX_CHANNEL NUM_RX_CHANNELS
#define LAST_TX_CHANNEL (FIRST_TX_CHANNEL + NUM_TX_CHANNELS - 1)
#define NUM_CHANNELS (NUM_TX_CHANNELS + NUM_RX_CHANNELS)

typedef uint8_t rfchan;

#define is_tx_chan(c) ((c) >= FIRST_TX_CHANNEL && (c) <= LAST_TX_CHANNEL)
#define is_rx_chan(c) ((c) >= FIRST_RX_CHANNEL && (c) <= LAST_RX_CHANNEL)

// These are the folders in the root of the filesystem.  Most are queues holding temp data until added to the dir
#define DIR_FOLDER "//dir/"
#define TMP_FOLDER "//tmp/"
#define WOD_FOLDER "//wod/"
#define ERRWOD_FOLDER "//err/"
#define TXT_FOLDER "//txt/"
#define EXP_FOLDER "//exp/"
#define CAN_FOLDER "//can/"

// These are the prefixes for files stored in the filesystem
#define WOD_PREFIX "wod"
#define ERRWOD_PREFIX "err"
#define EXP_PREFIX "ex"

// These are the TO callsigns for files added to Queues
#define WOD_DESTINATION "WOD"
#define ERRWOD_DESTINATION "ERRWOD"
#define TXT_DESTINATION "TXT"
#define EXP_DESTINATION "EXP"
#define CAN_DESTINATION "CAN"

/*
 * This is the maximum number of bytes a transmit packet can have,
 * buffers, error correction, and data.  This is the max size of a
 * reed-solomon RS(255,223) buffer.
 */
#define MAX_DATA_LEN 255

/*
 * This is the maximum number of info bytes a transmit packet can
 * have.  This is the maximum length with reed-solomon error
 * correction party data and header removed.
 */
#define AX25_MAX_INFO_BYTES_LEN (MAX_DATA_LEN - 32 - 16)

/*
 * This is the maximum number of bytes a receive packet can have.
 * Testing has shown that the receiver doesn't work with more than
 * this many bytes.  The bytes at the end are not correct, they are
 * leftovers from previous bytes.  This number does not include the
 * CRC, so it's the full data length.
 */
#define MAX_RX_DATA_LEN 250

/*
 * Length of the String for an AX25 callsign including dash, 2 digit
 * Digi, and null termination,
 */
#define MAX_CALLSIGN_LEN 10

/*
 * The max length of a holes list = ( AX25_MAX_DATA_LEN - 17 ) to nearest 6.
 */
#define MAX_PB_HOLES_LIST_BYTES 222

/*
 * Max length of a filename with its path.  This requires a shallow
 * dir structure.
 */
#define MAX_FILENAME_WITH_PATH_LEN 25

/*
 * This sets the size of buffers that are used to generate PFH bytes
 * or load from disk.
 */
#define MAX_BYTES_IN_PACSAT_FILE_HEADER 1024

/*
 * Any file over this size will be rejected as having no room.  This
 * is really just to confirm that the upload size is not corrupt.
 */
#define MAX_FILESIZE (512 * 1024)

#define PB_DEFAULT_TIMER_SEND_STATUS_PERIOD_SECONDS 30 //SECONDS(30)
#define UPLINK_DEFAULT_TIMER_SEND_STATUS_PERIOD_SECONDS 60 //SECONDS(30)

#define PB_CLIENT_TIMEOUT_SECONDS 600  // the maximum time a station can be on the PB
#define MAX_PKTS_IN_TX_PKT_QUEUE_FOR_TNC_TO_BE_BUSY 2 // TODO - Should be in MRAM and commandable. 2

/* T1 is the timeout for outstanding I frame or P bit.  Traditionally set to the Smoothed Rountrip Time (SRT), which is
 * calculated for the channel.  For a full duplex sat this is perhaps not appropriate.
 */
#define AX25_TIMER_T1_PERIOD SECONDS(3)
#define AX25_TIMER_T3_PERIOD SECONDS(30) /* Idle timeout if nothing heard */
#define AX25_RETRIES_N2 10 /* Number of retries permitted by the Data Link State Machine */

// Default is to send telemetry every 2 mins, time every 5 mins and save WOD every 5 mins
#define TAC_TIMER_SEND_TELEMETRY_PERIOD_SECONDS 120 //SECONDS(120)
#define TAC_TIMER_SEND_TIME_PERIOD_SECONDS (5 * 60) //SECONDS(5*60)
#define TAC_TIMER_SAVE_WOD_PERIOD_SECONDS (5 * 60)
#define TAC_TIMER_SAVE_ERRWOD_PERIOD_SECONDS (5 * 60)
#define TAC_TIMER_SEND_EXP_PERIOD_SECONDS (5 * 60)

#define TAC_MAX_EXPERIMENT_TIMEOUT_MINS 45 // default 45 minutes
/* Generate WOD/EXP files one or more times a day.  The size depends on the layout size and the WOD SAVE PERIOD
 * or the volume of CAN messages from the EXP.  We want this to be about a third or a half of a day, but not so
 * large that it is hard to download */
#define TAC_FILE_SIZE_TO_ROLL_WOD_4K_BLOCKS 3 // 12k
#define TAC_FILE_SIZE_TO_ROLL_ERRWOD_4K_BLOCKS 3 // 12k
#define TAC_FILE_SIZE_TO_ROLL_EXP_4K_BLOCKS 50 // 200k - This is just a safety limit as we expect them to tell us when a file is done.

// Run maintenance every 5 mins.  Maintenance should run very quickly
#define TAC_TIMER_MAINTENANCE_PERIOD SECONDS(5 * 60)

// Check the file queues every min
#define TAC_TIMER_CHECK_FILE_QUEUES_PERIOD SECONDS(1 * 60)

// Every second for reading ADC values, probably reduce this.
#define IO_TIMER_ADC_PERIOD CENTISECONDS(100)

/* These are the default periods to keep files in the dir, in seconds */
#define SECS_PER_DAY (24 * 60 * 60)
#define DIR_MAX_FILE_AGE (5 * SECS_PER_DAY) // 5 days to keep files
#define DIR_MAX_WOD_FILE_AGE (2 * SECS_PER_DAY) // 2 days to keep WOD files
#define DIR_MAX_ERRWOD_FILE_AGE (10 * SECS_PER_DAY) // 10 days for ERR WOD files

/*
 * 3 days to keep upload records.  This is reset when a station
 * uploads new data for a file.  Note that is should be long enough to
 * make sure that files are not purged while a station is trying to
 * upload it.  i.e. At least 3-5 mins.
 */
#define FTL0_DEFAULT_MAX_UPLOAD_RECORD_AGE_IN_DAYS 3

/*
 * At least this many bytes should be free after a file is uploaded.
 * Each disk block is 256 Bytes.  If this is set to 4*256 then we can
 * run out of space while uploading.  Some investigation is needed to
 * see why..
 */
#define UPLOAD_SPACE_THRESHOLD (5 * 256)

 /*
  * The number of file uploads that can be requested but not
  * completed.  Each will create a temporary file in the file system
  * and each takes up an entry in the file_uploads_table in MRAM.
  */
#define MAX_IN_PROCESS_FILE_UPLOADS 25

/*
 * TASK INFORMATION This is the info like stack sizes and priorities
 * for the tasks
 */
#define CONSOLE_STACK_SIZE (configMINIMAL_STACK_SIZE * 6)
#define CONSOLE_PRIORITY (tskIDLE_PRIORITY + 1)

#define TELEMETRY_STACK_SIZE (configMINIMAL_STACK_SIZE * 16)
#define TELEMETRY_PRIORITY (tskIDLE_PRIORITY + 1)

#define IO_STACK_SIZE (configMINIMAL_STACK_SIZE * 2)
#define IO_PRIORITY (tskIDLE_PRIORITY + 1)

// PACSAT Task stack sizes and priorities
#define RX_STACK_SIZE (configMINIMAL_STACK_SIZE * 2)
#define RX_PRIORITY (tskIDLE_PRIORITY + 4)
#define RX_PACKET_QUEUE_LEN 5
#define RX_EVENT_QUEUE_LEN 5

#define TX_STACK_SIZE (configMINIMAL_STACK_SIZE * 3)
#define TX_PRIORITY (tskIDLE_PRIORITY + 3)
#define TX_PACKET_QUEUE_LEN 5

#define AX25_STACK_SIZE (configMINIMAL_STACK_SIZE * 2)
#define AX25_PRIORITY (tskIDLE_PRIORITY + 2)

#define PB_STACK_SIZE (configMINIMAL_STACK_SIZE * 4)
#define PB_PRIORITY (tskIDLE_PRIORITY + 2)
#define PB_PACKET_QUEUE_LEN 5

#define UPLINK_STACK_SIZE (configMINIMAL_STACK_SIZE * 5)
#define UPLINK_PRIORITY (tskIDLE_PRIORITY + 2)
#define UPLINK_PACKET_QUEUE_LEN 5


// Telemetry constants
#define SYNC_LFSR_LONG 0x47cd215d
#define SYNC_LFSR_LONG_BITS 31
#define SYNC10b0 0xfa // 8b10b sync.
#define SYNC10b1 0x305
#ifdef UNDEFINE_BEFORE_FLIGHT
#define IDLE_TIMEOUT SECONDS(20)
#define SCIENCE_TIMEOUT MINUTES(2)
#else
#define SCIENCE_TIMEOUT MINUTES(15)
#define IDLE_TIMEOUT MINUTES(2)
#endif
#define BEACON_TIMEOUT CENTISECONDS(1550) /* Add some time to make up for wait time for carrier frequency stabilization */
#define SHORT_BEACON_TIMEOUT SECONDS(10)
#define BEACON_SILENCE CENTISECONDS(250) /* Silent carrier at start of a beacon--give time to reach right freq */
#define FRAMES_IN_SAFE_MODE 2


/*
 * Downlink timing and modulation constants
 */

/*
 * Rough value of TXPWRCOEFFB to power output of 5043 and PA.
 *
 * Note that PA has a power restriction right now, so higher values
 * are not yet known.
 *
 * dBm  TXPWRCOEFFB PA Output dBm
 * -15  95          10.6
 * -14  108         12.3
 * -13  123         13.5
 * -12  139         14.8
 * -11  158         16.2
 * -10  179         17.2
 * -9   203         18.3
 * -8   230         19.3
 * -7   261         19.9
 * -6   297         20.6
 * -5   336         21.12
 * -4   382
 * -3   433
 * -2   491
 * -1   557
 *  0   632
 */

/**
 * AX5043 radio constants
 */
#define AX5043_USES_TCXO // If this is not defined then we are using an XTAL

enum fec {
    FEC_NONE = 0,
    FEC_CONV = 1, /* Convolutional coding per AX5043. */
    FEC_COUNT
};

/*
 * We have three modulations:
 *
 * * MSK - FSK with a modulation index of .5.  This minimizes the
 *   bandwidth used by the signal to around 1.5 the data rate.
 *
 * * PSK - Phase shift keying, main bandwidth is the same as the data
 *   rate but it has a lot of spill over outside the main bandwidth
 *   due to the abrupt transitions between bits.
 *
 * * FSK2M - FSK with a modulation index of 2.  This spaces out the
 *   frequencies farther.  Especially at lower data rates, the two
 *   frequencies in MSK are very close together and very sensitive to
 *   the signal being off a small amount.  This should work better
 *   at lower data rates.  However, the bandwidth is 3 times the
 *   data rate.
 *
 * TODO - It's likely we will use FSK2M for lower data rates and
 * MSK/PSK for higher data rates, so those two could be consolidated
 * but leave them separate for now for experimenting.
 */
enum modulation {
    MODULATION_MSK = 0,
    MODULATION_PSK,
    MODULATION_FSK2M, /* Modulation index of 2. */
    MODULATION_COUNT
};

enum speed {
    /* Used for AFSK 1200 along with MSK, GFSK 9600 with PSK */
    SPEED_SPECIAL = 0,

    SPEED_1200,
    SPEED_2400,
    SPEED_4800,
    SPEED_9600,
    SPEED_19200,
    SPEED_25K,
    SPEED_50K,
    /*
     * Modulation at FSKM2 above 50K is not going to work, not enough
     * receive or transmit bandwidth.
     */
    SPEED_100K,
    SPEED_COUNT
};

typedef int radio_modulation;
#define MODULATION_INVALID -1

/* The modulation value is designed to be 8 bits. */
#define RADIO_MODULATION_SET(modulation, speed, fec) \
    (((fec) << 6) | ((modulation) << 4) | (speed))
#define RADIO_MODULATION_GET_FEC(mod) ((enum fec) (((mod) >> 6) & 3))
#define RADIO_MODULATION_GET_MOD(mod) ((enum modulation) (((mod) >> 4) & 3))
#define RADIO_MODULATION_GET_SPEED(mod) ((enum speed) ((mod) & 0xf))

bool radio_modulation_valid(radio_modulation mod);

const char *modulation_fec_str(radio_modulation mod);
const char *modulation_mod_str(radio_modulation mod);
const char *modulation_speed_str(radio_modulation mod);
bool str_to_fec(const char **str, enum fec *fec);
bool str_to_mod(const char **str, enum modulation *mod, enum speed *speed);
bool str_to_speed(const char **str, enum modulation mod, enum speed *speed);

/* Defined in ConsoleTask.c */
extern const uint32_t DCT_DEFAULT_FREQ[NUM_CHANNELS];
extern const radio_modulation DCT_DEFAULT_MODULATION[NUM_CHANNELS];
extern const uint8_t DCT_DEFAULT_MODE[NUM_CHANNELS];

#define DCT_DEFAULT_PA_DAC 133 /* Run the PA in pure class C. */
/* TODO - for flight set this to a reasonable value. */
#define DCT_DEFAULT_PA_POWER 5 /* Low power to start. */

/* TODO - Pick good values for these. */
/* We start throttling the PA output power at this PA temperature. */
#define PA_TEMP_START_THROTTLE 50
/* If this temperature is exceeded, shut down the PA. */
#define PA_TEMP_MAX 85

/* Define the maximum reflected power before we scale back the transmitter. */
#define MAX_PA_REFL_POWER 1500

/*
 * MET Constants.  The MET timer goes off every second.  Other time constants
 * mask a counter incremented every 1 second.
 */
/* TELEM_COLLECT_SECONDS and the mask below must match. */
#define TELEM_COLLECT_SECONDS 4
/*
 * Collect telemetry every time the bottom 2 bits are all set,
 * i.e. every 4 seconds.
 */
#define TELEM_COLLECT_MASK 2
/* Time receiver is on if in half duplex mode. */
#define HALF_DUPLEX_RX_TIME SECONDS(20)
/* If RSSI is lower than this, assume receiver is dead. */
#define MIN_RSSI_OK -150
#ifdef UNDEFINE_BEFORE_FLIGHT
/* Update the in-orbit time every 30 seconds. */
#define IN_ORBIT_UPDATE_PERIOD 30
#define CHECK_SCHEDULE_PERIOD 60
#define CHECK_ECLIPSE_PERIOD 5
#else
/* Update the in-orbit time every 30 seconds. */
#define IN_ORBIT_UPDATE_PERIOD 30
#define CHECK_SCHEDULE_PERIOD 60
#define CHECK_ECLIPSE_PERIOD 30
#endif
/* How long after boot do we assume it takes for everything to stabilize? */
#define MET_STABLE_TIME 30
#define TIMEOUT_NONE 0xFFFFFFFF

#define MIN_MAX_CLEAR_SECONDS (7 * SECS_PER_DAY) /* Once per week */

#ifdef UNDEFINE_BEFORE_FLIGHT
/* If no commands for this long after enabling time check, disable it. */
#define SW_COMMAND_TIME_TIMEOUT 120

/* If no commands for 2 weeks, do something */                         
#define NO_COMMAND_TIMEOUT (14 * SECS_PER_DAY))
#define MAX_DIAG_AGE 120 /* Two minutes for testing */

#else
/* If no commands for 2 days after enabling time check, disable it. */
#define SW_COMMAND_TIME_TIMEOUT (2 * SECS_PER_DAY)
/* If no commands for 2 weeks, do something. */
#define NO_COMMAND_TIMEOUT (14 * SECS_PER_DAY)
/* Don't mark diag telemetry from other IHUs invalid for 15 minutes. */
#define MAX_DIAG_AGE (15 * 60)
#endif

/* How many "short" resets before we power cycle? */
#define RESETS_BEFORE_POWER_CYCLE 5

#ifdef UNDEFINE_BEFORE_FLIGHT
/* Wait this long after we reach orbit before doing anything. */
#define POST_LAUNCH_WAIT_TIME 2
#else
/*
 * Specified in minutes--Wait this long after we reach orbit before
 * doing anything.
 */
#define POST_LAUNCH_WAIT_TIME 50
#endif

/*
 * Default voltages
 *
 * These voltages are in mV
 */
#define DEFAULT_AUTOSAFE_INTO 4500
#define DEFAULT_AUTOSAFE_OUTOF 5000
#define AUTOSAFE_MIN_HYSTERESIS 6

/*
 * The following is the ADC 8-bit solar panel voltage that will be
 * deemed enough to consider us in the sun
 */
#define SOLAR_VOLTS_IN_SUN_MIN 125

/*
 * Definitions for the CAN bus
 */

/*
 * These are the 4-bit address fields used in the can messages to
 * identify the source and destination.
 * See tasks/src/CANTask.c for details on the CAN header.
 */
#define CANA_ADDRESS    15
#define CANB_ADDRESS    14

/*
 * The CAN busses.  Note that the numbering here does not necessarily
 * match the CAN bus numbers on the actual chip.  These match what
 * goes out the connector.
 */
#define CANA   0
#define CANB   1

/* Where is RAM?  Used for memory scrubbing in main.c. */
#define RAM_START 0x08000000
#define RAM_END (RAM_START + 0x20000)

#endif /* CONFIG_H_ */
