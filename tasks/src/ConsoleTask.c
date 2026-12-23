/*
 * ConsoleTask.c
 *
 *  Created on: Mar 4, 2019
 *      Author: burns
 */
/*
 * Standard headers for Golf
 */
#include <ax5043.h>
#include <pacsat.h>
#include "stdarg.h"
#include "stdlib.h"
#include <ctype.h>
#include "nonvolManagement.h"
#include "sys_common.h"
#include "serialDriver.h"
#include "UplinkCommands.h"
#include "command_handler.h"
#include "TelemAndControlTask.h"
#include "consoleRoutines.h"
#include "radio.h"
#include "system.h"
#include "sys_core.h"
#include "gio.h"
#include "pinmux.h"
#include "spi.h"
#include "acp.h"
#include "het.h"
#include "i2c.h"
#include "rti.h"
#include "esm.h"
#include "adc_proc.h"
#include "mram.h"

//FreeRTOS headers
#include "FreeRTOS.h"
#include "os_task.h"

//Flight software headers
#include "downlink.h"
#include "SystemServiceEntry.h"
#include "spiDriver.h"
#include "i2cDriver.h"
#include "serialDriver.h"
#include "TMS570Hardware.h"
#include "ADS7828.h"
#include "I2cPoll.h"
#include "MET.h"
#include "nonvol.h"
#include "Max31331Rtc.h"
#include "GPIO9539.h"
#include "inet.h"
#include "errors.h"
#include "gpioDriver.h"
#include "LinearInterp.h"
#include "Buzzer.h"
#include "keyfile.h"

#ifdef BLINKY_HARDWARE
#include "Max31725Temp.h"
#endif

#include "canDriver.h" // For test routines
#include "TxTask.h" // for test routines
#include "PbTask.h" // for test routines
#include "pacsat_header.h" // for test routines
#include "pacsat_dir.h" // for dir commands and test routines
#include "redposix.h"
#include "Ax25Task.h"
#include "UplinkTask.h"


/* Must be long enough for worst case: Uploadtest20xxxxxx  which is 86 */
static char commandString[COM_STRING_SIZE];

/* Current and default frequencies. */
static uint32_t DCTFreq[NUM_CHANNELS];
#if NUM_CHANNELS == 5
const uint32_t DCT_DEFAULT_FREQ[NUM_CHANNELS] =
    { 145780000, 145810000, 145840000, 145870000, 435760000 };
#else
    { 145780000, 435760000 };
#endif

static radio_modulation DCTModulation[NUM_CHANNELS];
const radio_modulation DCT_DEFAULT_MODULATION[NUM_CHANNELS] = {
    RADIO_MODULATION_SET(MODULATION_MSK, SPEED_SPECIAL, FEC_NONE),
    RADIO_MODULATION_SET(MODULATION_MSK, SPEED_SPECIAL, FEC_NONE),
#if NUM_CHANNELS > 2
    RADIO_MODULATION_SET(MODULATION_MSK, SPEED_SPECIAL, FEC_NONE),
    RADIO_MODULATION_SET(MODULATION_MSK, SPEED_SPECIAL, FEC_NONE),
    RADIO_MODULATION_SET(MODULATION_MSK, SPEED_SPECIAL, FEC_NONE),
#endif
};

const uint8_t DCT_DEFAULT_MODE[NUM_CHANNELS] = { 0x15, 0x15, 0x15, 0x15, 15 };

extern bool InSafeMode, InScienceMode, InHealthMode;
extern bool TransponderEnabled, onOrbit, SimDoppler;
extern resetMemory_t SaveAcrossReset;
extern char *ErrMsg[];

bool TestPlayDead = false;


enum {
    nada=0,

    getTemp,
    getVoltages,
    getPowerFlags,
    RfPowPrint,
    getVersion,
    adcValues,
    reset,
    startWD,
    preflight,
    upTime,
    clrMinMax,
    getI2cState,
    internalWDTimeout,
    externalWDTimeout,
    pollI2c,
    I2c,
    dropBus,
    SMode,
    Tx,
    Telem,
    getState,
    testLED,
    CanPr,
    ComPr,
    Enable,
    MountFS,
    UnMountFS,
    FormatFS,
    LsFS,
    RmFS,
    mkdirFS,
    rmdirFS,
    SelectRFPowerLevels,
    SetDCTDrivePower,
    Freq,
    TxPow,
#ifdef AFSK_HARDWARE3
    TxDac,
    ACPSend,
    ACPTrace,
#endif
    showDownlinkSize,
    ignoreUmb,
    noticeUmb,
    initSaved,
    TestMemScrub,
    GetCommands,
    Gpio,
    TraceTELEM,
    SendCANMsg,
    SetCANLoopback,
    TraceCAN,
    GetCANCounts,
    getax5043,
    AxReg,
    RSSI,
    testFreq,
    testPLLrange,
    testAX5043,
    HelpAll,
    HelpDevo,
    HelpSetup,
    HelpPacsat,
    Help,
    MRAM,
    startRx,
    startTx,
    stopChan,
    txFr,
#ifdef DEBUG
    stackInfo,
    idleTime,
    testPacsat,
    testCallsigns,
    testTx,
    testPbOk,
    testPbStatus,
    testPbList,
    testPbClearList,
    testPfh,
    testPfhFile,
    testDecode,
    makePfhFiles,
    showPfh,
    testDir,
    listDir,
    testInternalFile,
    makeWodQueFile,
    makeTxtQueFile,
    sendUplinkStatus,
    testRetransmission,
    testUploadTable,
    listUploadTable,
    telem0,
#endif
    Monitor,
    mramHxd,
    expireFile,
    dirLoad,
    dirClear,
    getNextFileNumber,
    resetNextFileNumber,
    heapFree,
    Time,
    getRtc,
    regRtc,
    Modulation,
};

/*
 * These commands should only be required to setup a new board and
 * configure it.
 */
const commandPairs setupCommands[] = {
    { "init new proc",
      "Init DCT and MRAM stuff that will be set once for each unit",
      initSaved},
    { "freq",
      "Get/set/raise/lower/get the frequency",
      Freq,
      "[<chan> [[+|-]value[k|m]]]",
    },
    { "test freq",
      "xmit on frequency of specified channel",
      testFreq},
    { "txpow",
      "Get/set the tx power as a percentage 0-100",
      TxPow,
      "[<chan> [0-100]]",
    },
#ifdef AFSK_HARDWARE3
    { "txdac",
      "Set the tx DAC 0-255, the value used for transmit, or immediate (now)",
      TxDac,
      "0-100 [now]",
    },
    { "acpsend",
      "Set the given message to the ACP",
      ACPSend,
      "byte1 [byte2 [...]]",
    },
    { "acptrace",
      "Trace ACP messages",
      ACPTrace,
      "[off|on]",
    },
#endif
    { "test internal wd",
      "Force internal watchdog to reset CPU",
      internalWDTimeout},
    { "test external wd",
      "Force external watchdog to reset CPU",
      externalWDTimeout},
    { "test leds",
      "Flash the LEDs in order",
      testLED},
};

/*
 * These commands are used to operate the PB and the FTL0 system
 * through the console.
 */
const commandPairs pacsatCommands[] = {
    { "monitor",
      "Enable/disable monitoring of sent and received packets",
      Monitor,
      "[on|off|rx [on|off]|rssi [on|off]|tx [on|off]|packet [on|off]|raw [on|off]",
    },
    { "hxd",
      "Display Hex for file",
      mramHxd},
    { "expire file",
        "set the expiry date for a file so it expires now",
        expireFile},
    { "load dir",
      "Load the directory from the filesystem",
      dirLoad},
    { "clear dir",
      "Clear the directory but leave the files in filesystem",
      dirClear},
    { "next filenumber",
      "Show the next file number that the Dir will assign to an uploaded file",
      getNextFileNumber},
    { "reset filenumber",
      "Reset the next Dir file number to zero.",
      resetNextFileNumber},
};

/*
 * These commands should only be required when writing the software.
 * They should not be required for setting up new boards, configuring
 * the flight unit or an other task performed once the software is
 * complete.
 */
const commandPairs debugCommands[] = {
    { "test scrub",
      "Run the memory scrub routine once",
      TestMemScrub},
    { "test ax",
      "Read the revision and scratch registers",
      testAX5043},
    { "test pll",
      "test ax5043 PLL frequency range",
      testPLLrange,
      "<chan> <start_freq>[k|m] <stop freq>[k|m] [<incr>[k|m]]"
    },
    { "start rx",
      "Start up the 5043 receiver",
      startRx},
    { "start tx",
      "Start up the 5043 transmitter",
      startTx},
    { "stop chan",
      "Stop the ax5043",
      stopChan},
    { "txfr",
      "Transmit on the ax5043",
      txFr,
      "<chan> <dac> <start> [<stop> [<step> [axpower [paon]]]"
    },
    { "poll i2c",
      "Poll to see which I2c devices are there",
      pollI2c},
    { "i2c",
      "Do an I2C transaction",
      I2c,
      "<busnr> <addr> <rxcount> [<tx1> [<tx2> [...]]]",
    },
    { "tx",
      "Simulate FCC command to turn on/off tx",
      Tx,
      "[on|off]",
    },
    { "telem",
      "Turn telemetry handling on/off, off stops filesystem access.",
      Telem,
      "[on|off|enable|disable]",
    },
    { "get downlink size",
      "Debug-get sizes of downlink payloads and frames",
      showDownlinkSize},
    { "mram",
      "Get/set MRAM data",
      MRAM,
      "[size | test <blksize> 42 | clear | sr <nr>|all [val] | wake <nr> | sleep <nr> | wren <nr>",
    },
#ifdef DEBUG
    { "status",
      "Print some general status info",
      telem0},
    { "stackinfo",
      "Dump info about task stacks",
      stackInfo },
    { "idletime",
      "Dump the idle time over the last 1 second and 10 seconds",
      idleTime },
    { "test pacsat",
      "Run all of the PACSAT self tst routines",
      testPacsat},
    { "test callsigns",
      "Test the AX25 callsign routines",
      testCallsigns},
    { "test tx",
      "Test the Pacsat TX Packet routines",
      testTx},
    { "send pb status",
      "Immediately transmit the status of the PB",
      testPbStatus},
    { "test pb ok",
      "Test the Pacsat Broadcast by sending OK packet",
      testPbOk},
    { "test pb list",
      "Test the PB List add and remove functions",
      testPbList},
    { "clear pb list",
      "Clear the PB List add remove all stations",
      testPbClearList},
    { "test pfh",
      "Test the Pacsat File Header Routines",
      testPfh},
    { "test psf",
      "Test the Pacsat Files in MRAM",
      testPfhFile},
    { "pfh",
      "Display the PACSAT File header for a file",
      showPfh},
    { "test decode",
      "Test decode of AX25 packets",
      testDecode},
    { "make psf",
      "Make a set of test Pacsat Files in MRAM",
      makePfhFiles},
    { "test dir",
      "Test the Pacsat Directory.  The command 'make psf' must already have been run",
     testDir},
    { "list dir",
      "List the Pacsat Directory.",
      listDir},
    { "test internal file",
      "Generate a test internal file and add it to the directory",
      testInternalFile},
    { "test que wod",
     "Generate a test wod file and add it to the file queue",
     makeWodQueFile},
     { "test que txt",
      "test que txt <dir> Generate a test txt file and add it to the given dir",
      makeTxtQueFile},
    { "send uplink status",
      "Send Uplink status",
      sendUplinkStatus},
    { "test retransmission",
      "Test the AX25 I frame retransmission",
      testRetransmission},
    { "test upload table",
      "Test the storage of Upload records in the MRAM table",
      testUploadTable},
    { "list upload table",
      "List the Upload records in the MRAM table",
      listUploadTable},
#endif
};

const commandPairs commonCommands[] = {
    { "reset ihu",
      "Reset this processor",
      reset},
    { "uptime",
      "Display reset number and seconds",
      upTime},
    { "rssi",
      "Get the current RSSI reading(s) from the AX5043 Rx",
      RSSI,
      "[<chan>]",
    },
    { "temp",
      "Print board temperatures",
      getTemp},
    { "volt",
      "Print board voltages",
      getVoltages},
    { "powfl",
      "Print power good flags",
      getPowerFlags},
    { "rfpowpr",
      "Enable/disable printing RF power or clear max values",
      RfPowPrint,
      "[on|off|clr]",
    },
    { "trace telem",
      "Enable/Disable printing TELEMETRY messages",
      TraceTELEM },
    { "version",
      "Get board and software version info",
      getVersion,
      "[sw|board]",
    },
    { "adc",
      "Dump raw ADC values",
      adcValues,
    },
    { "get i2c",
      "What I2c devices are working?",
      getI2cState},
    { "heap free",
      "Show free bytes in the heap.",
      heapFree},
    { "time",
      "Get/set the number of seconds since the Unix epoch",
      Time,
      "[<value>]",
    },
    { "regrtc",
      "Read the specified register in the rtc",
      regRtc,
      "[<reg> [<value>]]",
    },
    { "rtc",
      "Get the status and time from the Real Time Clock",
      getRtc},
    { "mod",
      "Get/set the radio to the given modulation, speed, and error correction",
      Modulation,
      "[<chan> [afsk|gmsk|msk|psk][1200|2400|4800|9600|19200|25k|50k|100k][conv|]",
    },
    { "mount fs",
      "Mount the filesystem",
      MountFS},
    { "unmount fs",
      "unmount the filesystem",
      UnMountFS},
    { "format fs",
      "Format the filesystem",
      FormatFS},
    { "ls",
      "List files and directories in the filesystem",
      LsFS},
    { "rm",
      "Remove a file from the filesystem",
      RmFS},
    { "mkdir",
      "Make a directory in the filesystem",
      mkdirFS},
    { "rmdir",
      "Remove a directory from the filesystem",
      rmdirFS},
    { "get commands",
      "Get a list the last 4 s/w commands",
      GetCommands},
    { "gpio",
      "Display/set the values of GPIOS",
      Gpio,
      "[<num> [<value>]]",
    },
    { "send can",
      "Send a CAN bus message",
      SendCANMsg,
      "<canbus> <prio> <type> <id> <dest> [<byte1> [<byte2> [...]]]",
    },
    { "set can loopback",
      "Enable/Disable the CAN loopback",
      SetCANLoopback },
    { "trace can",
      "Enable/Disable printing CAN messages",
      TraceCAN },
    { "get can counts",
      "Display can message and error counts",
      GetCANCounts },
    { "get ax",
      "Get ax5043 status",
      getax5043},
    { "axreg",
      "Read ax5043 reg n from device",
      AxReg,
      "<chan> <startreg>[-<endreg>] [value]",
    },
    { "smode",
      "Set spacecraft mode",
      SMode,
      "[safe|fs|science]"
    },
#if 0
     { "set dct drive power",
       // "Set drive power for high and low power",
       SetDCTDrivePower},
    { "select dct power",
      "Set rf power used in safe or normal modes",
      SelectRFPowerLevels},
#endif
    { "start watchdog",
      "Start the watchdog",
      startWD},
    { "preflight init",
      "Initialize MRAM etc for flight",
      preflight},
#if 0
    { "clear minmax",
      "Clear the min, max, and CIU counts",
      clrMinMax},
    { "drop bus",
      "Assert a fail briefly so the bus switches drop out",
      dropBus},
    { "ignore umbilical",
      "Allow radios to go on with umbilical connected",
      ignoreUmb},
    { "heed umbilical",
      "Reverse effects of ignore umbilical",
      noticeUmb},
#endif
    { "comprint",
      "Enable/disable uplink command printing",
      ComPr,
      "[on|off]",
    },
    { "enable",
      "Enable/disable various settings",
      Enable,
      "[!][all|pb|upink|digi|telem|time|wod|errwod]",
    },
    { "helpall",
      "List all commands",
      HelpAll},
    { "helpdevo",
      "List commands for software developers",
      HelpDevo},
    { "helpsetup",
      "List commands for setting up new board",
      HelpSetup},
    { "helppacsat",
      "List commands for controlling the PB and Uploads (FTL0)",
      HelpPacsat},
    { "help",
      "List common commands",
      Help},
};

const struct command_table {
    const char *name;
    const commandPairs *pairs;
    unsigned int num_cmds;
} command_tables[] = {
#define HELP_COMMON_INDEX 0
    { "COMMON COMMANDS",
      commonCommands, sizeof(commonCommands) / sizeof(commandPairs) },
#define HELP_SETUP_INDEX 1
    { "SETUP COMMANDS",
      setupCommands, sizeof(setupCommands) / sizeof(commandPairs) },
#define HELP_PACSAT_INDEX 2
    { "PACSAT PB and Upload COMMANDS",
      pacsatCommands, sizeof(pacsatCommands) / sizeof(commandPairs) },
#define HELP_DEBUG_INDEX 3
    { "DEBUG COMMANDS",
      debugCommands, sizeof(debugCommands) / sizeof(commandPairs) },
    {}
};

static bool mram_mounted(void)
{
    REDDIR *pDir;

    pDir = red_opendir("//");
    if (pDir) {
        red_closedir(pDir);
        return true;
    }
    return false;
}

static int parse_mramnr(outf *outf, char **str, uint8_t *mramnr)
{
    int err = parse_uint8(str, mramnr, 0);

    if (err || *mramnr >= PACSAT_MAX_MRAMS) {
        outp(outf, "Invalid or out of range MRAM number\n");
        return -1;
    }
    return 0;
}

#ifdef DEBUG
static int parse_CAN_bus(char **str, uint8_t *canNum)
{
    char *t = next_token(str);

    if (!t)
        return -1;

    if (strlen(t) != 1)
        return -1;

    switch(*t) {
    case 'a':
    case 'A':
    case '0':
        *canNum = CANA;
        break;
    case 'b':
    case 'B':
    case '1':
        *canNum = CANB;
        break;
    default:
        return -1;
    }

    return 0;
}
#endif

static int parse_chan_de(outf *outf,
                         char **str, rfchan *dev, int off, bool doerr)
{
    uint8_t devb;
    int err = parse_uint8(str, &devb, 0);

    if (err) {
        if (doerr)
            outp(outf, "Invalid or missing channel number\n");
        return err;
    }
    if (devb >= NUM_CHANNELS - off) {
        if (doerr)
            outp(outf, "Give a channel number between 0 and %d\n",
                   NUM_CHANNELS - off - 1);
        return -100;
    }
    *dev = devb;
    return 0;
}

static int parse_chan_noerr(outf *outf, char **str, rfchan *dev, int off)
{
    return parse_chan_de(outf, str, dev, off, false);
}

static int parse_chan(outf *outf, char **str, rfchan *dev, int off)
{
    return parse_chan_de(outf, str, dev, off, true);
}

void console_command(struct outf *outf, char *cmdstr)
{
    int tablenum, commandNumber, index = 0;

    /*
     * Start of command parsing.  Go through each table, then
     * search the array of command string for one that matches the
     * beginning of the typed line.  When it is found, dispatch on
     * the string number.  There are enums which match the strings
     * to use for the case statements.
     */
    for (tablenum = 0;
         index == 0 && command_tables[tablenum].pairs;
         tablenum++) {
        const struct command_table *table = &command_tables[tablenum];

        for (commandNumber = 0;
             index == 0 && commandNumber < table->num_cmds;
             commandNumber++) {
            const commandPairs *cmd = &table->pairs[commandNumber];

            /*
             * If a command is found at the start of the type
             * commands, leave the loop.
             */
            if (strstr(commandString, cmd->typedCommand) == commandString) {
                index = cmd->indexVal;
                cmdstr = commandString + strlen(cmd->typedCommand);
            }
        }
    }

    /*
     * Here is the main command dispatch based on which command
     * number was found above.
     */
    switch (index) {
    case nada: {
        outp(outf, "Unknown command\n");
        break;
    }

    case MRAM: {
        char *cmd = next_token(&cmdstr);

        if (strcmp(cmd, "size") == 0) {
            int i;

            outp(outf, "MRAM Address Size=%d\n", getMRAMAddressSize());
            outp(outf, "Partition 0 size=%d, partition 1=%d\n",
                 getMRAMPartitionSize(0), getMRAMPartitionSize(1));
            for (i = 0; i < PACSAT_MAX_MRAMS; i++)
                outp(outf, "MRAM%d size is %dKBytes\n", i, getMRAMSize(i) / 1024);
        } else if (strcmp(cmd, "test") == 0) {
            uint8_t size, secret;
            int err;

            err = parse_uint8(&cmdstr, &size, 0);
            if (!err)
                err = parse_uint8(&cmdstr, &secret, 0);

            if (err || secret != 42) {
                outp(outf, "Invalid data, you run 'test mram <size> 42' where size is the blocksize to test, a power of 2 from 4 to 128\n");
                break;
            }

            if (mram_mounted()) {
                outp(outf, "Cowardly refusing to test a mounted MRAM.  Unmount before testing\n");
                break;
            }

            outp(outf, "NOTE:  This test will wipe out the file system and configuration values in MRAM.\n\n");

            testMRAM(size);
        } else if (strcmp(cmd, "clear") == 0) {
            if (mram_mounted()) {
                outp(outf, "Cowardly refusing to clear a mounted MRAM.  Unmount before testing\n");
                break;
            }

            SetupMRAM(outf);
            // Don't get confused by in orbit state!
            WriteMRAMBoolState(StateInOrbit, true);
        } else if (strcmp(cmd, "sr") == 0) {
            uint8_t sr;
            char *mramnrs = next_token(&cmdstr), *end;
            int err;
            unsigned int i, first = 0, last = PACSAT_MAX_MRAMS - 1;

            if (!mramnrs) {
                outp(outf, "Must give an MRAM number or 'all'\n");
                break;
            }

            if (strcmp(mramnrs, "all") != 0) {
                first = strtoul(mramnrs, &end, 0);
                if (*end != '\0' || first > 255) {
                    outp(outf, "Invalid mram number, %d to %d or 'all'\n",
                         0, PACSAT_MAX_MRAMS - 1);
                    break;
                }
                last = first;
            }
            err = parse_uint8(&cmdstr, &sr, 0);
            if (err) {
                for (i = first; i <= last; i++)
                    outp(outf, "MRAM%d: status 0x%x\n", i, readMRAMStatus(i));
                break;
            }

            for (i = first; i <= last; i++) {
                writeMRAMStatus(i, sr);
                outp(outf, "Set MRAM%d status to 0x%x\n", i, sr);
            }
        } else if (strcmp(cmd, "wren") == 0) {
            bool stat;
            uint8_t num;

            if (parse_mramnr(outf, &cmdstr, &num))
                break;

            stat = writeEnableMRAM(num);
            outp(outf, "stat for MRAM %d is %d; sr is %x\n", num, stat,
                 readMRAMStatus(num));
        } else if (strcmp(cmd, "wake") == 0) {
            uint8_t num;

            if (parse_mramnr(outf, &cmdstr, &num))
                break;

            MRAMWake(num);
        } else if (strcmp(cmd, "sleep") == 0) {
            uint8_t num;

            if (parse_mramnr(outf, &cmdstr, &num))
                break;

            MRAMSleep(num);
        } else {
            outp(outf, "Unknown mram command, see help\n");
        }
        break;
    }

#ifdef DEBUG
    case Gpio: {
        uint16_t gpio;
        int err = parse_uint16(&cmdstr, &gpio, 0);
        Gpio_Use i;
        bool val;

        if (err) {
            for (i = (Gpio_Use) 0; i < NumberOfGPIOs; i++)
                outp(outf, "%s(%d):%d\n", GPIOToName(i), i, GPIOIsOn(i));
            break;
        }

        i = (Gpio_Use) gpio;

        if (i >= NumberOfGPIOs) {
            outp(outf, "Invalid GPIO number %d, use 'gpio' to find the number\n",
                 gpio);
            break;
        }

        err = parse_bool(&cmdstr, &val);
        if (err) {
            outp(outf, "%s(%d):%d\n", GPIOToName(i), i, GPIOIsOn(i));
            break;
        }

        if (val)
            GPIOSetOn(i);
        else
            GPIOSetOff(i);
        outp(outf, "Set %s(%d) to %d\n", GPIOToName(i), i, GPIOIsOn(i));
        break;
    }

    case SendCANMsg: {
        uint8_t canNum, priority, type, dest;
        int err = parse_CAN_bus(&cmdstr, &canNum);
        uint32_t id;
        uint8_t msg[64];
        unsigned int i;

        if (err) {
            outp(outf, "Invalid or missing can bus\n");
            break;
        }

        err = parse_uint8(&cmdstr, &priority, 0);
        if (err) {
            outp(outf, "Invalid or missing priority\n");
            break;
        }

        err = parse_uint8(&cmdstr, &type, 0);
        if (err) {
            outp(outf, "Invalid or missing type\n");
            break;
        }

        err = parse_uint32(&cmdstr, &id, 0);
        if (err) {
            outp(outf, "Invalid or missing id\n");
            break;
        }

        err = parse_uint8(&cmdstr, &dest, 0);
        if (err) {
            outp(outf, "Invalid or missing dest\n");
            break;
        }

        for (i = 0; ; i++) {
            uint8_t v;

            err = parse_uint8(&cmdstr, &v, 0);
            if (err == -1)
                break;
            if (err) {
                outp(outf, "Invalid message byte %d\n", i);
                i = 65;
                break;
            }
            if (i > 64) {
                outp(outf, "Message too long, 64 bytes max\n");
                break;
            }
            msg[i] = v;
        }
        if (i > 64)
            break;
        if (!CANSend(canNum, priority, type, id, dest, msg, i))
            outp(outf, "Error sending CAN message.\n");
        break;
    }

    case SetCANLoopback: {
        uint8_t canNum;
        int err = parse_CAN_bus(&cmdstr, &canNum);
        bool enable;

        err |= parse_bool(&cmdstr, &enable);

        if (err) {
            outp(outf, "Invalid format: set can loopback <canbus> 0|1\n");
            break;
        }
        if (canNum >= NUM_CAN_BUSSES) {
            outp(outf, "Invalid can bus: %d\n", canNum);
            break;
        }

        CANEnableLoopback(canNum, enable);
        outp(outf, "CAN loopback %s\n", enable ? "enabled" : "disabled");
        break;
    }

    case TraceTELEM: {
        extern bool trace_telem;
        bool enable;
        int err = parse_bool(&cmdstr, &enable);

        if (err) {
            outp(outf, "Must specify on/off to enable/disable TELEM trace\n");
            break;
        }

        trace_telem = enable;
        outp(outf, "TELEM tracing %s\n", enable ? "enabled" : "disabled");
        break;
    }

    case TraceCAN: {
        extern bool trace_can;
        bool enable;
        int err = parse_bool(&cmdstr, &enable);

        if (err) {
            outp(outf, "Must specify on/off to enable/disable CAN trace\n");
            break;
        }

        trace_can = enable;
        outp(outf, "CAN tracing %s\n", enable ? "enabled" : "disabled");
        break;
    }

    case GetCANCounts: {
        uint8_t canNum;
        int err = parse_CAN_bus(&cmdstr, &canNum);
        struct can_counts c;

        if (err) {
            outp(outf, "Invalid or no can bus number given\n", canNum);
            break;
        }
        if (canNum >= NUM_CAN_BUSSES) {
            outp(outf, "Invalid can bus: %d\n", canNum);
            break;
        }

        CANGetCounts(canNum, &c);
        outp(outf, " RX messages: %u\n", c.rx_msgs);
        outp(outf, " RX long messages: %u\n", c.rx_long_msgs);
        outp(outf, " RX messages lost: %u\n", c.rx_msgs_lost);
        outp(outf, " RX invalid start seq: %u\n", c.rx_msgs_invalid_start_seq);
        outp(outf, " RX invalid long msg: %u\n", c.rx_msgs_unsupported_long_msg);
        outp(outf, " RX sequence mismatch: %u\n", c.rx_msgs_sequence_mismatch);
        outp(outf, " RX msg too long: %u\n", c.rx_msgs_long_msg_too_long);
        outp(outf, " RX new msg in msg: %u\n", c.rx_msgs_new_source_in_long_msg);
        outp(outf, " RX bit stuff: %u\n", c.rx_err_bit_stuff_count);
        outp(outf, " RX form: %u\n", c.rx_err_form_count);
        outp(outf, " RX crc: %u\n", c.rx_err_crc_count);

        outp(outf, " TX message: %u\n", c.tx_msgs);
        outp(outf, " TX long : %u\n", c.tx_long_msgs);
        outp(outf, " TX bit0: %u\n", c.tx_err_bit0_count);
        outp(outf, " TX bit1: %u\n", c.tx_err_bit1_count);
        outp(outf, " TX no ack: %u\n", c.tx_err_no_ack_count);
        break;
    }
#endif
    case GetCommands: {
        extern uint8_t SWCmdRing[SW_CMD_RING_SIZE];
        int i = 0;

        outp(outf, "Commands received since reset: Hw=%d,Sw=%d\n\r",
             GetHWCmdCount(), GetSWCmdCount());

        outp(outf, "\n\rSoftware Commands received:\n\r");
        for (i = 0; i < SW_CMD_RING_SIZE; i++){
            outp(outf, "%d/%d ", SWCmdRing[i]>>5, SWCmdRing[i] & 0x1f);
        }

        outp(outf, "\n\r");
        break;
    }

    case TestMemScrub:{
        ScrubECCMemory((uint64_t *) 0x08000000, 0x20000);
        break;
    }

    case Freq: {
        rfchan chan;
        int err = parse_chan_noerr(outf, &cmdstr, &chan, 0);
        uint32_t val, freq;
        char *t;

        if (err) {
            for (chan = 0; chan < NUM_CHANNELS; chan++)
                outp(outf, "%s%d--MRAM: %d, Memory: %d\n",
                     is_tx_chan(chan) ? "Tx" : "Rx", chan,
                     ReadMRAMFreq(chan), DCTFreq[chan]);
            break;
        }

        t = next_token(&cmdstr);
        if (!t) {
            outp(outf, "%s%d--MRAM: %d Memory: %d\n",
                 is_tx_chan(chan) ? "Tx" : "Rx", chan,
                 ReadMRAMFreq(chan), DCTFreq[chan]);
            break;
        }

        freq = DCTFreq[chan];

        if (*t == '+') {
            t++;
            err = parse_freq(&t, &val);
            if (err) {
                outp(outf, "Invalid value\n");
                break;
            }
            freq += val;
        } else if (*t == '-') {
            t++;
            err = parse_freq(&t, &val);
            if (err) {
                outp(outf, "Invalid value\n");
                break;
            }
            freq -= val;
        } else {
            err = parse_freq(&t, &freq);
            if (err) {
                outp(outf, "Invalid value\n");
                break;
            }
        }
        DCTFreq[chan] = freq;
        WriteMRAMFreq(chan, DCTFreq[chan]);
        quick_setfreq(chan, DCTFreq[chan]);

        outp(outf, "Set %s%d=%d\n", is_tx_chan(chan) ? "Tx" : "Rx", chan,
             DCTFreq[chan]);
        break;
    }

    case TxPow: {
        uint8_t power;
        rfchan chan;
        int err = parse_chan_noerr(outf, &cmdstr, &chan, 0);

        if (err) {
            for (chan = 0; chan < NUM_CHANNELS; chan++)
                outp(outf, "chan%u power = %d%%\n", chan, get_tx_power(chan));
#ifdef AFSK_HARDWARE3
            outp(outf, "curr tx power = %d%%\n", get_tx_curr_pow());
            outp(outf, "max tx power = %d%%\n", get_tx_max_pow());
#endif
            break;
        }

        err = parse_uint8(&cmdstr, &power, 0);
        if (err) {
            outp(outf, "chan%u power = %d%%\n", chan, get_tx_power(chan));
            break;
        }

#ifdef AFSK_HARDWARE3
        if (chan == FIRST_TX_CHANNEL)
            set_tx_pow_perm(power);
#endif
        set_tx_power(chan, power);
        outp(outf, "chan%u power set to %d%%\n", chan, power);
        break;
    }

#ifdef AFSK_HARDWARE3
    case TxDac: {
        uint8_t val;
        int err;
        char *t;

        err = parse_uint8(&cmdstr, &val, 0);
        if (err) {
            outp(outf, "Current Tx DAC val is %d\n", get_tx_dac_val());
            break;
        }

        t = next_token(&cmdstr);
        if (!t) {
            set_tx_dac_val(val);
            outp(outf, "TX DAC val set to %d\n", val);
        } else if (strcmp(t, "now") == 0) {
            set_tx_dac(val);
            outp(outf, "Current DAC val set to %d\n", val);
        } else {
            outp(outf, "Unknown modifier: %s\n", t);
        }
        break;
    }

    case ACPSend: {
        unsigned int i;
        unsigned char buf[ACP_MSG_SIZE];
        int err;

        memset(buf, 0, sizeof(buf));
        err = parse_uint8(&cmdstr, &buf[0], 0);
        if (err) {
            outp(outf, "Invalid first byte\n");
            break;
        }

        for (i = 1; i < ACP_MSG_SIZE; i++) {
            err = parse_uint8(&cmdstr, &buf[i], 0);
            if (err)
                break;
        }
        err = acp_send(buf);
        if (err)
            outp(outf, "Error sending ACP message: %d\n", err);
        else
            outp(outf, "ACP message sent\n");
        break;
    }

    case ACPTrace: {
        char *t = next_token(&cmdstr);

        if (!t) {
            outp(outf, "ACP trace is %s\n", acp_trace ? "on" : "off");
            break;
        }
        if (strcmp(t, "on") == 0) {
            acp_trace = true;
        } else if (strcmp(t, "off") == 0) {
            acp_trace = false;
        } else {
            outp(outf, "Unknown setting: %s\n", t);
        }
        break;
    }
#endif

    case initSaved: {
        // Init this thing from scratch (address size, data size,
        // partitions etc).
        initMRAM(true);
        IHUInitSaved(); //Init stuff that we won't want to change on reboot
        SetupMRAM(outf);    //Init stuff that do change (epoch number etc)
        break;
    }

    case MountFS: {
        if (red_mount("/") == -1) {
            outp(outf, "Unable to mount filesystem: %s\n",
                 red_strerror(red_errno));
        } else {
            outp(outf, "Filesystem mounted\n");
            // Create the base folders
            dir_check_folders();
        }
        break;
    }

    case UnMountFS: {
        if (red_umount("/") == -1) {
            outp(outf, "Unable to unmount filesystem: %s\n",
                 red_strerror(red_errno));
        } else {
            outp(outf, "Filesystem unmounted\n");
        }
        break;
    }

    case FormatFS: {
        if (red_format("/") == -1) {
            outp(outf, "Unable to format filesystem: %s\n",
                 red_strerror(red_errno));
        } else {
            outp(outf, "Filesystem formatted\n");
        }
        break;
    }

    case LsFS: {
        REDDIR *pDir;
        char *t = next_token(&cmdstr);

        int i=0;
        if (t == NULL || strlen(t) == 0){
            pDir = red_opendir("//");
            outp(outf, "//:\n");
        } else {
            outp(outf, "%s:\n", t);
            pDir = red_opendir(t);
        }
        if (pDir == NULL) {
            outp(outf, "Unable to open dir %s: %s\n", t, red_strerror(red_errno));
            outp(outf, "Make sure the path is fully qualified and starts with //\n");
            break;
        }
        outp(outf, "Name          Blks     Size      mtime      ctime\n");
        outp(outf, "------------ ----- -------- ---------- ----------\n");

        uint32_t total_bytes = 0;
        uint32_t total_blocks = 0;
        REDDIRENT *pDirEnt;

        /*
         * Set error to zero so we can distinguish between a real
         * error and the end of the DIR,
         */
        red_errno = 0;
        pDirEnt = red_readdir(pDir);
        while (pDirEnt != NULL) {
            outp(outf, "%-12s %5d %8d %10u %10u\n", pDirEnt->d_name,
                 pDirEnt->d_stat.st_blocks,
                 (int) pDirEnt->d_stat.st_size,
                 pDirEnt->d_stat.st_mtime,
                 pDirEnt->d_stat.st_ctime);
            total_bytes += pDirEnt->d_stat.st_size;
            total_blocks += pDirEnt->d_stat.st_blocks;
            pDirEnt = red_readdir(pDir);
            i++;
        }
        outp(outf, "(%d files)\n",i);
        if (red_errno != 0) {
            outp(outf, "Error reading directory: %s\n",
                 red_strerror(red_errno));
        }

        int32_t rc = red_closedir(pDir);
        if (rc != 0) {
            outp(outf, "Unable to close dir: %s\n", red_strerror(red_errno));
        }
        outp(outf, "Total File Blocks: %d Bytes: %d\n",
             total_blocks, total_bytes);

        // Now check and print the available disk space
        REDSTATFS redstatfs;
        rc = red_statvfs("/", &redstatfs);
        if (rc != 0) {
            outp(outf, "Unable to check disk space with statvfs: %s\n",
                 red_strerror(red_errno));
        } else {
            outp(outf, "Free blocks: %d of %d.  Free Bytes: %d\n",
                 redstatfs.f_bfree, redstatfs.f_blocks,
                 redstatfs.f_frsize * redstatfs.f_bfree);
            outp(outf, "Available File Ids: %d of %d.  \n",
                 redstatfs.f_ffree, redstatfs.f_files);
        }
        break;
    }

    case RmFS:
        {
            char *t = next_token(&cmdstr);

            if (!t || strlen(t) == 0) {
                outp(outf, "Usage: rm <file name with path>\n");
                break;
            }

            int32_t fp = red_unlink(t);

            if (fp == -1) {
                outp(outf, "Unable to remove file %s : %s\n",
                     t, red_strerror(red_errno));
            }
            break;
        }

    case SelectRFPowerLevels:
        {
            uint16_t args[4];

            args[0] = parseNumber(&cmdstr);
            args[1] = parseNumber(&cmdstr);
            args[2] = parseNumber(&cmdstr);
            args[3] = parseNumber(&cmdstr);

            outp(outf, "Select %s power for safe, %s power for normal on primary\n",
                 args[0] ? "HIGH" : "LOW", args[1] ? "HIGH" : "LOW");
            outp(outf, "Select %s power for safe, %s power for normal on secondary\n",
                 args[2] ? "HIGH" : "LOW", args[3] ? "HIGH" : "LOW");
            SimulateSwCommand(SWCmdNSSpaceCraftOps,SWCmdOpsSelectDCTRFPower,args,4); //Send to others
            break;
        }
    case SetDCTDrivePower:
        {
            uint16_t args[4];

            args[0] = parseNumber(&cmdstr);
            args[1] = parseNumber(&cmdstr);
            args[2] = parseNumber(&cmdstr);
            args[3] = parseNumber(&cmdstr);
            outp(outf, "Set primary low power to %d, secondary low power to %d\n",
                 args[0], args[1]);
            outp(outf, "Set primary high power to %d, secondary high power to %d\n",
                 args[2], args[3]);
            //SimulateSwCommand(SWCmdNSTelemetry,SWCmdTlmDCTDrivePwr,args,4);
            break;
        }

    case showDownlinkSize:{
#define memberSize(type, member) sizeof(((type *)0)->member)
        outp(outf, "\nPayload Sizes: Header=%d,"
             "RTHealth=%d (common=%d,common2=%d,specific=%d),"
             "\nmin=%d,max=%d,WODHealth=%d\n",
             sizeof(header_t), sizeof(realTimePayload_t),
             sizeof(commonRtMinmaxWodPayload_t),
             sizeof(commonRtWodPayload_t),
             sizeof(realtimeSpecific_t),
             sizeof(minValuesPayload_t),
             sizeof(maxValuesPayload_t),
             sizeof(WODHousekeepingPayload_t));

        outp(outf, "Frame sizes: \n"
             "      Payload Only,   Current Filler   Current Size\n");

        outp(outf, "RT         %03d           \n",
#if 0
             "RT2        %03d          \n",
             sizeof(realTimeFrame_t),
#endif
             sizeof(realTimeFrame_t));
#if 0
        sizeof(realTimeMinFrame_t) - memberSize(realTimeMinFrame_t, filler),
            memberSize(realTimeMinFrame_t, filler), sizeof(realTimeMinFrame_t),
            sizeof(realTimeMaxFrame_t) - memberSize(realTimeMaxFrame_t, filler),
            memberSize(realTimeMaxFrame_t, filler), sizeof(realTimeMaxFrame_t)
#endif
            outp(outf, "WOD        %03d       \n",
                 sizeof(WODFrame_t));
#if 0
        sizeof(allWOD1Frame_t) - memberSize(allWOD1Frame_t, filler),
            memberSize(allWOD1Frame_t, filler), sizeof(allWOD1Frame_t),
            sizeof(allWOD2Frame_t) - memberSize(allWOD2Frame_t, filler),
            memberSize(allWOD2Frame_t, filler), sizeof(allWOD2Frame_t),
            sizeof(allWOD3Frame_t) - memberSize(allWOD3Frame_t, filler),
            memberSize(allWOD3Frame_t, filler), sizeof(allWOD3Frame_t)
#endif
            //            outp(outf, "SafeData   %03d       \n",
            //                   sizeof(safeDataFrame_t));
            //                   sizeof(safeWODFrame_t));
#if 0
            sizeof(safeData1Frame_t) - memberSize(safeData1Frame_t, filler),
            memberSize(safeData1Frame_t, filler), sizeof(safeData1Frame_t),
            sizeof(safeWODFrame_t) - memberSize(safeWODFrame_t, filler),
            memberSize(safeWODFrame_t, filler), sizeof(safeWODFrame_t)
#endif

            break;
    }

    case ignoreUmb:
        //OverrideUmbilical(true);
        break;

    case noticeUmb:
        //OverrideUmbilical(false);
        break;

    case testLED: {
        GPIOSetOn(LED1);
        GPIOSetOn(LED2);
        vTaskDelay(SECONDS(2));
        GPIOSetOff(LED1);
        vTaskDelay(SECONDS(2));
        GPIOSetOn(LED1);
        GPIOSetOff(LED2);
        vTaskDelay(SECONDS(2));
        GPIOSetOff(LED1);
        break;
    }

    case Tx: {
        bool val;
        int err = parse_bool(&cmdstr, &val);

        if (!err) {
            if (val) {
                SimulateHWCommand(CMD_ALL_ON);
                inhibitTransmit = false;
            } else {
                SimulateHWCommand(CMD_TX_OFF);
                inhibitTransmit = true;
            }
        }
        outp(outf, "Transmit is %s\n",
             inhibitTransmit ? "disabled" : "enabled");
        break;
    }

    case Telem: {
        bool enable;
        int err = parse_bool(&cmdstr, &enable);

        if (!err)
            disable_telem = !enable;

        outp(outf, "telem is %s\n", disable_telem ? "off" : "on");
        break;
    }

    case ComPr: {
        bool enable;
        int err = parse_bool(&cmdstr, &enable);

        if (!err)
            EnableCommandPrint(enable);
        outp(outf, "Uplink command printing is %s\n", enable ? "on" : "off");
        break;
    }

    case Enable: {
        char *t = next_token(&cmdstr);
        CommandAndArgs comarg;

        while (t) {
            bool enable = true;
            bool handled = false;
            bool all;

            if (*t == '!') {
                enable = false;
                t++;
            }
            all = strcmp(t, "all") == 0;
            if (all || strcmp(t, "pb") == 0) {
                WriteMRAMBoolState(StatePbEnabled, enable);
                handled = true;
            }
            if (all || strcmp(t, "uplink") == 0) {
                WriteMRAMBoolState(StateUplinkEnabled, enable);
                handled = true;
            }
            if (all || strcmp(t, "digi") == 0) {
                WriteMRAMBoolState(StateDigiEnabled, enable);
                handled = true;
            }
            if (all || strcmp(t, "telem") == 0) {
                comarg.command = SWCmdTlmEnableTelemBroadcast;
                if (enable)
                    comarg.arguments[0] = 1;
                else
                    comarg.arguments[0] = 0;
                comarg.arguments[1] = 0;
                TlmSWCommands(&comarg);
                handled = true;
            }
            if (all || strcmp(t, "time") == 0) {
                comarg.command = SWCmdTlmEnableTimeBroadcast;
                if (enable)
                    comarg.arguments[0] = 1;
                else
                    comarg.arguments[0] = 0;
                comarg.arguments[1] = 0;
                TlmSWCommands(&comarg);
                handled = true;
            }
            if (all || strcmp(t, "wod") == 0) {
                comarg.command = SWCmdTlmEnableWod;
                if (enable)
                    comarg.arguments[0] = 1;
                else
                    comarg.arguments[0] = 0;
                comarg.arguments[1] = 0;
                comarg.arguments[2] = 0;
                TlmSWCommands(&comarg);
                handled = true;
            }
            if (all || strcmp(t, "errwod") == 0) {
                comarg.command = SWCmdTlmEnableErrWod;
                if (enable)
                    comarg.arguments[0] = 1;
                else
                    comarg.arguments[0] = 0;
                comarg.arguments[1] = 0;
                comarg.arguments[2] = 0;
                TlmSWCommands(&comarg);
                handled = true;
            }
            if (!handled)
                outp(outf, "Unknown enable: %s\n", t);
            t = next_token(&cmdstr);
        }
        outp(outf, "Enabled: pb=%d, uplink=%d, digi=%d, telem=%d, time=%d, wod=%d, errwod=%d\n",
             ReadMRAMBoolState(StatePbEnabled),
             ReadMRAMBoolState(StateUplinkEnabled),
             ReadMRAMBoolState(StateDigiEnabled),
             ReadMRAMBoolState(StateTelemBroadcastEnabled),
             ReadMRAMBoolState(StateTimeBroadcastEnabled),
             ReadMRAMBoolState(StateWodEnabled),
             ReadMRAMBoolState(StateErrWodEnabled));
        break;
    }

    case SMode: {
        char *t = next_token(&cmdstr);

        if (t) {
            if (strcmp(t, "safe") == 0) {
                SimulateSwCommand(SWCmdNSSpaceCraftOps,SWCmdOpsSafeMode,
                                  NULL, 0);
            } else if (strcmp(t, "fs") == 0) {
                SimulateSwCommand(SWCmdNSSpaceCraftOps,SWCmdOpsFSMode,
                                  NULL, 0);
            } else if (strcmp(t, "science") == 0) {
                SimulateSwCommand(SWCmdNSSpaceCraftOps,SWCmdOpsScienceMode,
                                  NULL, 0);
            } else {
                outp(outf, "Unknown mode: %s\n", t);
                break;
            }
        }
        outp(outf, "SMode: %s\n", getSpacecraftModeStr());
        break;
    }

    case internalWDTimeout: {
        ForceInternalWatchdogTrigger();
        break;
    }

    case externalWDTimeout: {
        ForceExternalWatchdogTrigger();
        break;
    }

    case pollI2c: {
        I2CDevicePoll();
        break;
    }

    case I2c: {
        unsigned int busnum;
        uint8_t txbuf[32], rxbuf[32];
        uint32_t i, txcount, rxcount;
        uint8_t addr;
        int err;
        bool rv;

        err = parse_uint32(&cmdstr, &busnum, 0);
        if (err) {
            outp(outf, "Invalid or no bus number given\n");
            break;
        }
        if (busnum >= NUM_I2C_BUSSES) {
            outp(outf, "Invalid I2C bus, range is 0-%u\n", NUM_I2C_BUSSES - 1);
            break;
        }
        err = parse_uint8(&cmdstr, &addr, 0);
        if (err) {
            outp(outf, "Invalid or no address given\n");
            break;
        }
        err = parse_uint32(&cmdstr, &rxcount, 0);
        if (err) {
            outp(outf, "Invalid or no receive count given\n");
            break;
        }
        if (rxcount > sizeof(rxbuf)) {
            outp(outf, "rx count too large, max is %u\n", sizeof(rxbuf));
            break;
        }
        for (txcount = 0; txcount <= sizeof(txbuf); ) {
            err = parse_uint8(&cmdstr, &txbuf[txcount], 0);
            if (err)
                break;
            txcount++;
        }
        rv = I2cSendCommand((I2cBusNum) busnum, addr,
                            txbuf, txcount, rxbuf, rxcount);
        if (!rv) {
            outp(outf, "Error from I2C send\n");
            break;
        }
        outp(outf, "Successful I2C transaction\n");
        if (rxcount > 0) {
            outp(outf, "RX Data:");
            for (i = 0; i < rxcount; i++)
                outp(outf, " %2.2x", rxbuf[i]);
        }
        outp(outf, "\n");
        break;
    }

    case getI2cState: {
        outp(outf, "I2c device state: (1 is ok)\n"
             "   PacSat CPU Temp: %d, Tx Temp: %d    RTC: %d\n",
             CpuTempIsOk(),TxTempIsOk(),RTCIsOk());
        break;
    }

    case startRx:{
        rfchan chan;
        int err = parse_chan(outf, &cmdstr, &chan, 1);

        if (err)
            break;
        start_rx(chan, DCTFreq[chan], DCTModulation[chan]);
        break;
    }

    case startTx:{
        rfchan chan;
        int err = parse_chan(outf, &cmdstr, &chan, 0);

        if (err)
            break;
        start_tx(chan, DCTFreq[chan], DCTModulation[chan]);
        break;
    }

    case stopChan: {
        rfchan chan;
        int err = parse_chan(outf, &cmdstr, &chan, 0);

        if (err)
            break;
        stop_chan(chan);
        break;
    }

    case txFr: {
        rfchan chan;
        int err = parse_chan(outf, &cmdstr, &chan, 0);
        uint32_t freq, start_freq, stop_freq, step_freq;
        uint8_t dacval, axpower, paon;

        if (err)
            break;
        err = parse_uint8(&cmdstr, &dacval, 0);
        if (err) {
            outp(outf, "Missing or invalid DAC val\n");
            break;
        }
        err = parse_freq(&cmdstr, &start_freq);
        if (err) {
            outp(outf, "Missing or invalid frequency\n");
            break;
        }
        err = parse_freq(&cmdstr, &stop_freq);
        if (err)
            stop_freq = start_freq;
        err = parse_freq(&cmdstr, &step_freq);
        if (err)
            step_freq = 10000000;
        err = parse_uint8(&cmdstr, &axpower, 0);
        if (err)
            axpower = 80;
        err = parse_uint8(&cmdstr, &paon, 0);
        if (err)
            paon = 1;

        for (freq = start_freq; freq <= stop_freq; freq += step_freq) {
            stop_chan(chan);
            start_tx(chan, freq, DCTModulation[chan]);
            if (paon)
                GPIOSetOn(SSPAPower);
#ifdef AFSK_HARDWARE3
            set_tx_dac(dacval);
#endif
            set_tx_power(chan, axpower);
            test_freq(chan, freq, DCTModulation[chan], 0);
        }
        stop_chan(chan);
        break;
    }

    case upTime: {
        logicalTime_t time;

        getTime(&time);
        outp(outf, "IHU time:  Resets=%i,seconds=%i\n",
             time.IHUresetCnt,time.METcount);
        getTimestamp(&time);
        outp(outf, "Timestamp time:  Epoch=%i,seconds=%i\n",
             time.IHUresetCnt, time.METcount);
        outp(outf, "Poweron Time since preflight: %d seconds\n",
             getSecondsInOrbit());
        outp(outf, "Unix time in secs: %d\n", getUnixTime());
        if (!time_valid)
            outp(outf, "***Unix Time is not valid\n");

        outp(outf, "Short boot count: %d, short boot flag %d\n\r",
             SaveAcrossReset.earlyResetCount,
             SaveAcrossReset.wasStillEarlyInBoot);
        break;
    }
    case preflight: {
        PreflightInitNow(outf);
        break;

    }
    case startWD: {
        SWISetWDTimer();
        dwdReset();
        SWIStartWatchdog();
        break;
    }
    case reset: {
        vTaskDelay(CENTISECONDS(50));
        ProcessorReset();
        break;
    }

    case RfPowPrint: {
        bool enable;
        char *s = next_token(&cmdstr);

        if (!s) {
            outp(outf, "rf power print is %s\n", print_rf_power ? "on" : "off");
            outp(outf, "Max forward = %u\n", max_tx_forward_power);
            outp(outf, "Max reflected = %u\n", max_tx_refl_power);
            break;
        }
        if (strcmp(s, "on") == 0) {
            enable = true;
        } else if (strcmp(s, "off") == 0) {
            enable = false;
        } else if (strcmp(s, "clr") == 0) {
            max_tx_forward_power = 0;
            max_tx_refl_power = 0;
            outp(outf, "Max RF power values cleared.\n");
            break;
        } else {
            outp(outf, "Unknown option: %s\n", s);
        }
        print_rf_power = enable;
        outp(outf, "Set rf power print %s\n", enable ? "on" : "off");
        break;
    }

    case getTemp: {
#ifdef BLINKY_HARDWARE
        uint8_t temp8;
        if(Get8BitTemp31725(CpuTemp,&temp8)){
            outp(outf, "Cpu temp: ");
            print8BitTemp(temp8);
        } else {
            outp(outf, "CPU Temp request failed\n");
        }
        if(Get8BitTemp31725(TxTemp,&temp8)){
            outp(outf, "  Transmitter temp: ");
            print8BitTemp(temp8);
            outp(outf, "\n");
        } else {
            outp(outf, "\nTransmitter temp request failed\n");
        }
#elif defined AFSK_HARDWARE
        outp(outf, "CPU temp: %d\n", board_temps[TEMPERATURE_VAL_CPU]);
        outp(outf, "PA temp: %d\n", board_temps[TEMPERATURE_VAL_PA]);
        outp(outf, "Power temp: %d\n", board_temps[TEMPERATURE_VAL_POWER]);
#ifdef AFSK_HARDWARE3
        outp(outf, "Osc temp: %d\n", board_temps[TEMPERATURE_VAL_OSC]);
#endif
#else
        outp(outf, "\nNo temperature available\n");
#endif
        break;
    }

    case getVoltages: {
#ifdef AFSK_HARDWARE
        outp(outf, "3.3V: %d\n", board_voltages[VOLTAGE_VAL_3v3]);
        outp(outf, "1.2V: %d\n", board_voltages[VOLTAGE_VAL_1v2]);
        outp(outf, "5V: %d\n", board_voltages[VOLTAGE_VAL_5v]);
        outp(outf, "Battery: %d\n", board_voltages[VOLTAGE_VAL_BATTERY]);
#else
        outp(outf, "\nNo voltages available\n");
#endif
        break;
    }

    case getPowerFlags: {
#ifdef AFSK_HARDWARE
        outp(outf, "5V: %d\n", board_power_flags[POWER_FLAG_5V]);
        outp(outf, "LNA: %d\n", board_power_flags[POWER_FLAG_LNA]);
        outp(outf, "SSPA: %d\n", board_power_flags[POWER_FLAG_SSPA]);
        outp(outf, "AX5043: %d\n", board_power_flags[POWER_FLAG_AX5043]);
#else
        outp(outf, "\nNo power flags available\n");
#endif
        break;
    }

    case getVersion: {
        char *type = next_token(&cmdstr);

        if (!type) {
            printID(outf);
            outp(outf, "Board version: %d\n", board_version);
            break;
        }

        if (strcmp(type, "sw") == 0) {
            printID(outf);
        } else if (strcmp(type, "board") == 0) {
            outp(outf, "Board version: %d\n", board_version);
        } else {
            outp(outf, "Unknown version info, must be 'sw' or 'board'\n");
        }
        break;
    }

    case adcValues: {
        uint16_t i;
        int err = parse_uint16(&cmdstr, &i, 0);

        if (err) {
            for (i = 0; i < NUM_ADC_VALUES; i++)
                outp(outf, "%s(%d):%d raw:%d\n", adc_num_to_str(i), i,
                     adc_get_val(i), adc_get_raw_val(i));
            break;
        }
        outp(outf, "%s(%d):%d raw:%d\n", adc_num_to_str(i), i, adc_get_val(i),
             adc_get_raw_val(i));
        break;
    }

    case testAX5043: {
        int i;

        for (i = 0; i < NUM_CHANNELS; i++)
            ax5043Test(i);
        break;
    }

    case getax5043: {
        rfchan chan;
        int err = parse_chan(outf, &cmdstr, &chan, 0);

        if (err)
            break;
        ax5043Dump(chan);
        break;
    }

    case AxReg: {
        rfchan chan;
        int err = parse_chan(outf, &cmdstr, &chan, 0);
        uint16_t regstart;
        uint16_t regend;
        uint16_t i;
        uint8 val;

        if (err)
            break;

        err = parse_uint16_range(&cmdstr, &regstart, &regend, 0);
        if (err) {
            outp(outf, "Invalid start or end register\n");
            break;
        }

        err = parse_uint8(&cmdstr, &val, 0);
        if (err) {
            for (i = regstart; i <= regend; i++) {
                unsigned int val = ax5043ReadReg(chan, i);

                outp(outf, "ax5043 %d reg 0x%3.3x = %3d (0x%2.2x)\n",
                     chan, i, val, val);
            }
            break;
        }
        if (regstart != regend) {
            outp(outf, "Cannot set multiple registers\n");
            break;
        }

        ax5043WriteReg(chan, regstart, val);
        break;
    }

    case RSSI: {
        rfchan chan;
        int err = parse_chan(outf, &cmdstr, &chan, 0);
        int rssi;

        if (err) {
            for (chan = 0; chan < NUM_CHANNELS; chan++) {
                rssi = get_rssi(chan);
                outp(outf, "Channel %d RSSI is %02x = %d dBm\n",
                     chan, rssi, ((int16_t)rssi) - 255);
            }
            break;
        }
        rssi = get_rssi(chan);
        outp(outf, "Channel %d RSSI is %02x = %d dBm\n",
             chan, rssi, ((int16_t)rssi) - 255);
        break;
    }

    case testFreq: {
        // This is so we can find what the receive frequency is on
        // first build
        rfchan chan;
        int err = parse_chan(outf, &cmdstr, &chan, 0);
        uint32_t freq;

        if (err)
            break;

        freq = DCTFreq[chan];

        outp(outf, "Testing TX for channel %d\n", chan);
        test_freq(chan, freq,
                  RADIO_MODULATION_SET(MODULATION_MSK,
                                       SPEED_SPECIAL, FEC_NONE), 0);
        break;
    }

    case testPLLrange: {
        rfchan chan;
        int err = parse_chan(outf, &cmdstr, &chan, 0);
        uint32_t start, end, incr;

        if (err)
            break;
        err = parse_freq(&cmdstr, &start);
        if (err) {
            outp(outf, "Missing or invalid start frequency\n");
            break;
        }
        err = parse_freq(&cmdstr, &end);
        if (err) {
            outp(outf, "Missing or invalid end frequency\n");
            break;
        }
        err = parse_freq(&cmdstr, &incr);
        if (err)
            incr = 1000000;
        outp(outf, "Testing the PLL range from %u to %u incr %u for channel: %d\n",
             start, end, incr, chan);

        // test the range of the receiver on 2m
        test_pll_range(chan,
                       RADIO_MODULATION_SET(MODULATION_MSK,
                                            SPEED_9600, FEC_NONE),
                       0, start, end, incr);
        break;
    }

#ifdef DEBUG
    case stackInfo: {
        unsigned int i;

        outp(outf, "%-22s %6s %6s\n", "Task Name", "Size", "Usage");
        outp(outf, "%-22s %6s %6s\n", "---------", "----", "-----");
        for (i = 0; ; i++) {
            const char *name;
            uint32_t size, usage;

            if (get_stack_usage(i, &name, &size, &usage))
                break;
            outp(outf, "%-22s %6u %6u\n", name, size, usage);
        }
        break;
    }

    case idleTime: {
        uint32_t total = 0;
        unsigned int i;

        for (i = 0; i < NUM_IDLE_COUNTERS; i++)
            total += idle_counters[i];
        total = (total + 5) / 10;
        outp(outf, "idle count: %u\n", last_idle_time);
        outp(outf, "idle count (10s): %u\n", total);
        outp(outf, "base count: %u\n", base_idle_time);
        if (base_idle_time > 0) {
            outp(outf, "idle: %u%%\n", ((last_idle_time * 100 + 50)
                                        / base_idle_time));
            outp(outf, "idle (10s): %u%%\n", ((total * 100 + 50)
                                              / base_idle_time));
        }
        break;
    }

        /* G0KLA TEST ROUTINES
         * This is a subset of the self tests.  They do not cause a transmission
         * It does create a test file in the directory that needs to be removed manually
         */
    case testPacsat: {
        if (!pb_test_callsigns(outf)) {
            debug_print("### Callsign TEST FAILED\n");
            break;
        }
        if (!test_ax25_util_decode_packet(outf)) {
            debug_print("### Packet Decode TEST FAILED\n");
            break;
        }
        if (!pb_test_list(outf)) {
            debug_print("### pb list TEST FAILED.  ** was PB Enabled??\n"
                        "  Use 'open pb' to enable it ** \n");
            break;
        }
        if (!pb_clear_list()) {
            debug_print("### pb list clear TEST FAILED\n");
            break;
        }
        if (!tx_test_make_packet(10)) {
            debug_print("### tx make packet TEST FAILED\n");
            break;
        }
        if (!test_pfh()) {
            debug_print("### pfh TEST FAILED\n");
            break;
        }
        if (!test_pfh_file()) {
            debug_print("### pfh TEST FILE FAILED\n");
            break;
        }
        if (!test_ftl0_upload_table()) {
            debug_print("### FTL0 Upload Table TEST FAILED\n");
            break;
        }

        debug_print("### ALL TESTS PASSED\n");
        break;
    }

    case testCallsigns: {
        bool rc = pb_test_callsigns(outf);
        break;
    }

    case testPbOk: {
        bool rc = pb_test_ok(outf);
        break;
    }

    case testPbStatus: {
        pb_send_status();
        break;
    }

    case testPbList: {
        bool rc = pb_test_list(outf);
        if (rc != TRUE)
            debug_print (".. was PB Enabled?? Use 'open pb' to enable it \n");
        break;
    }

    case testPbClearList: {
        bool rc = pb_clear_list();
        break;
    }

    case testTx: {
        uint32_t length;
        int err;

        err = parse_uint32(&cmdstr, &length, 0);
        if (err)
            length = 10;

        tx_test_make_packet(length);
        break;
    }

    case testPfh: {
        bool rc = test_pfh();
        break;
    }

    case testPfhFile: {
        bool rc = test_pfh_file();
        break;
    }

    case makePfhFiles: {
        bool rc = test_pfh_make_files();
        break;
    }

    case testDir: {
        bool rc = test_pacsat_dir();
        break;
    }

    case testInternalFile:{
        bool rc = test_pfh_make_internal_file("//testfile");
        break;
    }
    case makeWodQueFile:{
        bool rc = tac_test_wod_file();
        break;
    }
    case makeTxtQueFile:{
        char *t = next_token(&cmdstr);
        bool rc = tac_test_txt_file(t);
        break;
    }

    case testDecode: {
        bool rc = test_ax25_util_decode_packet(outf);
        break;
    }

    case sendUplinkStatus: {
        ax25_send_status();
        break;
    }

    case testRetransmission: {
        bool rc = test_ax25_retransmission(outf);
        break;
    }

    case testUploadTable: {
        bool rc = test_ftl0_upload_table();
        break;
    }

    case listUploadTable: {
        bool rc = ftl0_debug_list_upload_table();
        break;
    }

    case showPfh: {
        char *t = next_token(&cmdstr);
        if (!t || strlen(t) == 0) {
            outp(outf, "Usage: pfh <file name with path>\n");
            break;
        }
        HEADER pfh;
        int rc = pfh_load_from_file(t, &pfh);
        if (rc == EXIT_SUCCESS) {
            pfh_debug_print(&pfh);
        } else {
            debug_print("No valid PFH found in file %s\n",t);
        }
        break;
    }

    case listDir: {
        // pass NULL to print from the head of the list
        dir_debug_print(NULL);
        break;
    }

    case telem0: {
        DisplayTelemetry(outf, 0);
        break;
    }

#endif /* DEBUG */

    case Monitor: {
        bool val;
        int err;
        char *t = next_token(&cmdstr);

        if (!t) {
            outp(outf, "Packet Rx: %s\n", monitorRxPackets ? "on" : "off");
            outp(outf, "Packet RSSI: %s\n", monitorRSSI ? "on" : "off");
            outp(outf, "Packet Tx: %s\n", monitorTxPackets ? "on" : "off");
            outp(outf, "raw: %s\n", monitor_raw ? "on" : "off");
            break;
        }
        if (strcmp(t, "on") == 0) {
            monitorRxPackets = true;
            monitorRSSI = true;
            monitorTxPackets = true;
            outp(outf, "All packet monitors on\n");
        } else if (strcmp(t, "off") == 0) {
            monitorRxPackets = false;
            monitorRSSI = false;
            monitorTxPackets = false;
            outp(outf, "All packet monitors off\n");
        } else if (strcmp(t, "packet") == 0) {
            err = parse_bool(&cmdstr, &val);
            if (!err) {
                monitorRxPackets = val;
                monitorTxPackets = val;
            }
            outp(outf, "Packet Rx: %s\n", monitorRxPackets ? "on" : "off");
        } else if (strcmp(t, "rx") == 0) {
            err = parse_bool(&cmdstr, &val);
            if (!err)
                monitorRxPackets = val;
            outp(outf, "Packet Rx: %s\n", monitorRxPackets ? "on" : "off");
        } else if (strcmp(t, "tx") == 0) {
            err = parse_bool(&cmdstr, &val);
            if (!err)
                monitorTxPackets = val;
            outp(outf, "Packet Tx: %s\n", monitorTxPackets ? "on" : "off");
        } else if (strcmp(t, "rssi") == 0) {
            err = parse_bool(&cmdstr, &val);
            if (!err)
                monitorRSSI = val;
            outp(outf, "Packet RSSI: %s\n", monitorRSSI ? "on" : "off");
        } else if (strcmp(t, "raw") == 0) {
            err = parse_bool(&cmdstr, &val);
            if (!err)
                monitor_raw = val;
            outp(outf, "raw: %s\n", monitor_raw ? "on" : "off");
        } else {
            outp(outf, "Unknown setting: %s\n", t);
            break;
        }
        break;
    }

    case mkdirFS: {
        char *t = next_token(&cmdstr);

        if (!t && strlen(t) == 0) {
            outp(outf, "Usage: mkdir <file name with path>\n");
            break;
        }

        int32_t rc = red_mkdir(t);
        if (rc == -1) {
            outp(outf, "Unable make dir %s: %s\n", t, red_strerror(red_errno));
        }
        break;
    }

    case rmdirFS: {
        char *t = next_token(&cmdstr);

        if(!t || strlen(t)== 0){
            outp(outf, "Usage: rmdir <file name with path>\n");
            break;
        }

        int32_t rc = red_rmdir(t);

        if (rc == -1) {
            if (red_errno == RED_EBUSY)
                outp(outf, "Unable remove dir that contains other files or directories: %s\n",
                     t, red_strerror(red_errno));
            else
                outp(outf, "Unable remove dir %s: %s\n",
                     t, red_strerror(red_errno));
        }
        break;
    }

    case mramHxd: {
        char *t = next_token(&cmdstr);

        if (!t || strlen(t) == 0) {
            outp(outf, "Usage: hxd <file name with path>\n");
            break;
        }

        char read_buffer[512];
        int32_t fp = red_open(t, RED_O_RDONLY);

        if (fp != -1) {
            int32_t numOfBytesRead = red_read(fp, read_buffer,
                                              sizeof(read_buffer));

            outp(outf, "Read returned: %d\n",numOfBytesRead);
            if (numOfBytesRead == -1) {
                outp(outf, "Unable to read file: %s\n",
                     red_strerror(red_errno));
            } else {
                int q=0,n=0;
                while ( q*20 < numOfBytesRead) {
                    for (n=0; n < 20; n++) {
                        if ((q*20 + n) < numOfBytesRead)
                            outp(outf, "%02x ", read_buffer[q*20+n]);
                        else
                            outp(outf, "   ");
                    }
                    outp(outf, "|");
                    for (n=0; n < 20; n++) {
                        if ((q*20 + n) < numOfBytesRead) {
                            if (isprint(read_buffer[q*20+n]))
                                outp(outf, "%c", (char *)read_buffer[q*20+n]);
                            else
                                outp(outf, ".");
                        }
                    }
                    q++;
                    outp(outf, "\n");

                }
            }

            int32_t rc = red_close(fp);
            if (rc != 0) {
                outp(outf, "Unable to close file: %s\n",
                     red_strerror(red_errno));
            }
        } else {
            outp(outf, "Unable to open %s for reading: %s\n",
                 t, red_strerror(red_errno));
        }
        outp(outf, "\n");
        break;
    }

    case expireFile: {
        char *t = next_token(&cmdstr);
        if (!t || strlen(t) == 0) {
            outp(outf, "Usage: expire file <file name with path>\n");
            break;
        }
        HEADER pfh;
        int rc = pfh_load_from_file(t, &pfh);
        if (rc == EXIT_SUCCESS) {
            uint32_t now = getUnixTime(); //set this to the current time, which will expire the file
            pfh.expireTime = now;
            pfh_update_pacsat_header(&pfh,t);
            dir_load();
            debug_print("Reset expiry date for file %s\n",t);
        } else {
            debug_print("No valid PFH found in file %s\n",t);
        }
        break;
    }

    case dirLoad:{
        bool rc = dir_load();
        break;
    }

    case dirClear:{
        dir_free();
        break;
    }

    case getNextFileNumber: {
        uint32_t next_file_id = dir_next_file_number();
        outp(outf, "Next File Number from the Dir will be: %04x\n",
             next_file_id);
        break;
    }

    case resetNextFileNumber: {
        WriteMRAMHighestFileNumber(0);
        outp(outf, "Next file number reset to zero\n");
        break;
    }

    case heapFree: {
        outp(outf, "Free heap size: %d\n",xPortGetFreeHeapSize());
        break;
    }

    case Time: {
        uint32_t t;
        int err = parse_uint32(&cmdstr, &t, 0);

        if (err) {
            outp(outf, "Unix time in secs: %d\n", getUnixTime());
            if (!time_valid)
                outp(outf, "***Unix Time is not valid\n");
        } else {
            outp(outf, "Setting unix time to: %d\n", t);
            setUnixTime(t);
            time_valid = true;
            //outp(outf, "Setting RTC\n");
            if (RTCIsOk()) {
                bool set = SetRtcTime31331(&t);
                if (set) {
                    outp(outf, "Setting RTC\n");
                } else {
                    outp(outf, "Failed to set RTC\n");
                }
            }
        }
        break;
    }

    case getRtc: {
        bool rc = false;
        uint32_t time;

        rc = GetRtcTime31331(&time);
        if (rc == FALSE)
            outp(outf, " Error, time unavailable\n");
        else {
            outp(outf, "Time: %d vs IHU Unix time %d\n", time, getUnixTime());
            if (!time_valid)
                outp(outf, "***Unix time is not valid\n");
        }
        break;
    }

    case regRtc: {
        uint8_t readReg;
        int err = parse_uint8(&cmdstr, &readReg, 0);
        bool status;
        uint8_t data;

        if (err) {
            uint8_t data[8];

            readReg = 0;
            status = I2cSendCommand(MAX31331_PORT,MAX31331_ADDR,
                                    &readReg, 1, &data, 8);
            outp(outf, "Status=%d, reg values are: "
                 "%2.2x %2.2x %2.2x %2.2x %2.2x %2.2x %2.2x %2.2x\n",
                 status, data[0], data[1], data[2], data[3],
                 data[4], data[5], data[6], data[7]);
            break;
        }

        status = I2cSendCommand(MAX31331_PORT,MAX31331_ADDR,
                                &readReg, 1, &data, 1);
        outp(outf, "Status=%d, reg %d value: 0x%x\n",
             status,readReg,data);
        break;
    }

    case Modulation: {
        const char *modstr;
        radio_modulation mod;
        enum fec fec;
        enum modulation modulation;
        enum speed speed;
        int err;
        rfchan chan;

        err = parse_chan_noerr(outf, &cmdstr, &chan, 0);
        if (err) {
            for (chan = 0; chan < NUM_CHANNELS; chan++) {
                mod = DCTModulation[chan];
                outp(outf, "channel %d: %s%s%s\n", chan,
                     modulation_mod_str(mod), modulation_speed_str(mod),
                     modulation_fec_str(mod));
            }
            break;
        }

        modstr = next_token(&cmdstr);
        if (!modstr) {
            mod = DCTModulation[chan];
            outp(outf, "channel %d: %s\n", chan,
                 modulation_mod_str(mod), modulation_speed_str(mod),
                 modulation_fec_str(mod));
            break;
        }

        if (!str_to_mod(&modstr, &modulation, &speed)) {
            outp(outf, "Invalid modulation type, must be afsk, gmsk, msk, fsk2m, or psk.\n");
            break;
        }
        if (!str_to_speed(&modstr, modulation, &speed)) {
            outp(outf, "Invalid speed, must be 1200, 2400, 4800, 9600, 19200, 25k, 50k or 100k.\n");
            outp(outf, "  afsk only supports 1200, gmsk only supports 9600\n");
            break;
        }
        if (!str_to_fec(&modstr, &fec)) {
            outp(outf, "Invalid fed, must be empty or conv.\n");
            break;
        }

        mod = RADIO_MODULATION_SET(modulation, speed, fec);
        outp(outf, "Setting Radio %u to %s%s%s.\n", chan,
             modulation_mod_str(mod), modulation_speed_str(mod),
             modulation_fec_str(mod));

        WriteMRAMModulation(chan, mod);
        DCTModulation[chan] = mod;
        if (is_tx_chan(chan)) {
            /*
             * Transmit task will set the mode as necessary so it
             * doesn't change while transmitting.
             */
            tx_modulation = mod;
        } else if (rxing(chan)) {
            start_rx(chan, DCTFreq[chan], DCTModulation[chan]);
        }
        break;
    }

    case HelpAll: {
        char *t = next_token(&cmdstr);
        int i;

        if (!t || strlen(t) == 0){
            outp(outf, "\n***LIST OF ALL COMMANDS:\n");
            t = "";
        } else {
            outp(outf, "\n***LIST OF ALL COMMANDS CONTAINING %s:\n", t);
        }
        for (i = 0; command_tables[i].pairs; i++) {
            outp(outf, "\n%s:\n", command_tables[i].name);
            printHelp(outf, t, command_tables[i].pairs,
                      command_tables[i].num_cmds);
        }
        break;
    }

    case Help:
    case HelpPacsat:
    case HelpSetup:
    case HelpDevo: {
        const struct command_table *table = NULL;
        char *t = next_token(&cmdstr);

        if (index == Help)
            table = &command_tables[HELP_COMMON_INDEX];
        else if (index == HelpPacsat)
            table = &command_tables[HELP_PACSAT_INDEX];
        else if (index == HelpSetup)
            table = &command_tables[HELP_SETUP_INDEX];
        else if (index == HelpDevo)
            table = &command_tables[HELP_DEBUG_INDEX];

        if (!table)
            break;

        if (!t || strlen(t) == 0){
            outp(outf, "\n***LIST OF %s COMMANDS:\n\n", table->name);
            t = "";
        } else {
            outp(outf, "\n***LIST OF %s COMMANDS CONTAINING %s:\n\n",
                 table->name, t);
        }
        printHelp(outf, t, table->pairs, table->num_cmds);
        break;
    }

    default:
        outp(outf, "Unknown command\n");
    }
}

void outp(outf *outf, const char *format, ...)
{
    va_list ap;

    va_start(ap, format);
    outf->out(outf, format, ap);
    va_end(ap);
}

void RealConsoleTask(void)
{
    /* Block for 500ms. */
    char *cmdstr;
    bool DoEcho = true;
    rfchan chan;

    for (chan = 0; chan < NUM_CHANNELS; chan++) {
        DCTFreq[chan] = ReadMRAMFreq(chan);
        if ((DCTFreq[chan] < 999000) || (DCTFreq[chan] > 600000000))
            DCTFreq[chan] = DCT_DEFAULT_FREQ[chan];
        quick_setfreq(chan, DCTFreq[chan]);
        DCTModulation[chan] = ReadMRAMModulation(chan);
    }

    // For watchdog when it is called with "current task"
    vTaskSetApplicationTaskTag((xTaskHandle) 0, (pdTASK_HOOK_CODE) ConsoleTsk);

    while (true) {
        if (DoEcho) {
            SerialPutString(PRINTF_COM, "Pacsat", 0);
        }
        receiveLine(PRINTF_COM, commandString, '>', DoEcho);
        if (commandString[0] == 0)
            continue; /* Ignore blank lines */

        console_command(&printf_outf, cmdstr);
    }
}
