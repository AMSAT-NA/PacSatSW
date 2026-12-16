/*
 * MRAMManagement.c
 *
 *  Created on: Jun 5, 2019
 *      Author: bfisher
 *
 *
 *      Manage the overall contents of MRAM.
 *
 */
#include <pacsat.h>
#include "redposix.h"
#include "nonvolManagement.h"
#include "nonvol.h"
#include "spiDriver.h"
#include "TelemAndControlTask.h"
#include "UplinkTask.h"
#include "pacsat_dir.h"

static const MRAMmap_t *ptr = (MRAMmap_t *) 0;

char *spacecraft_mode_str[3] = {
    "SAFE",
    "FILE SYSTEM",
    "SCIENCE"
};

SpacecraftMode_t getSpacecraftMode() {
    return (SpacecraftMode_t)spacecraftMode;
}

char *getSpacecraftModeStr() {
    return spacecraft_mode_str[getSpacecraftMode()];
}

void setSpacecraftMode(SpacecraftMode_t m) {
    WriteMRAMSpacecraftMode(m);
    // cache this in memory so we do not have to read it from MRAM every time.
    spacecraftMode = m;
}

SpacecraftMode_t getLastSpacecraftMode() {
    return (SpacecraftMode_t)lastSpacecraftMode;
}

char *getLastSpacecraftModeStr() {
    return spacecraft_mode_str[getLastSpacecraftMode()];
}

void setLastSpacecraftMode(SpacecraftMode_t m) {
    WriteMRAMLastSpacecraftMode(m);
    // cache this in memory so we do not have to read it from MRAM every time.
    lastSpacecraftMode = m;
}
/*
 * Here is where we read and write the non-boolean values.  Start out
 * with some macros since the code for reading and writing each state
 * value is nearly identical.
 *
 * The values are stored in a pair, one inverted, and then compared on
 * return.  This should catch bit flips more easily.
 */
#define WRITE_FIELD(datatype, field, index, newval)                     \
{                                                                       \
    bool NVstat;                                                        \
    datatype value[2];                                                  \
    size_t offset = offsetof(MRAMmap_t, StatesInMRAM.field);            \
                                                                        \
    offset += (index) * sizeof(value);                                  \
    value[0] = (newval);                                                \
    value[1] = ~(newval);                                               \
    NVstat = writeNV(value, sizeof(value), NVConfigData, offset);       \
    if (NVstat == FALSE)                                                \
        ReportError(MRAMwrite, FALSE, CharString, (int)#field);         \
}

#define WRITE_UINT32(field, value) WRITE_FIELD(uint32_t, field, 0, value)
#define WRITE_UINT32_ARRAY(field, idx, value) WRITE_FIELD(uint32_t, field, \
                                                          idx, value)
#define WRITE_UINT16(field, value) WRITE_FIELD(uint16_t, field, 0, value)
#define WRITE_UINT8(field, value) WRITE_FIELD(uint8_t, field, 0, value)
#define WRITE_UINT8_ARRAY(field, idx, value) WRITE_FIELD(uint8_t, field, \
                                                         idx, value)

#define READ_FIELD(datatype, field, index, defaultOnFail, rettype)      \
    ({                                                                  \
    bool NVstat;                                                        \
    datatype value[2];                                                  \
    size_t offset = offsetof(MRAMmap_t, StatesInMRAM.field);            \
                                                                        \
    offset += index * sizeof(value);                                    \
    NVstat = readNV(value, sizeof(value), NVConfigData, offset);        \
    if (NVstat == FALSE) {                                              \
        ReportError(MRAMread, FALSE, CharString, (int)#field);          \
        return defaultOnFail;                                           \
    }                                                                   \
    if (value[0] != (datatype) ~value[1]) {                             \
        debug_print("MRAM read fail at %s %d %d: %d %d\n", #field,      \
                    index, offset, value[0], value[1]);                 \
        return defaultOnFail;                                           \
    }                                                                   \
    (rettype) value[0];                                                 \
})

#define READ_UINT32(field, defOnFail) READ_FIELD(uint32_t, field, 0,    \
                                                 defOnFail, uint32_t)
#define READ_UINT32_ARRAY(field, idx, defOnFail) READ_FIELD(uint32_t, field, \
                                                            idx, defOnFail, \
                                                            uint32_t)
#define READ_UINT16(field, defOnFail) READ_FIELD(uint16_t, field, 0,    \
                                                 defOnFail, uint16_t)
#define READ_UINT8(field, defOnFail) READ_FIELD(uint8_t, field, 0, defOnFail, \
                                                uint8_t)
#define READ_UINT8_RANGE(field, defOnFail, min, max)                    \
({                                                                      \
    uint8_t val = READ_UINT8(field, defOnFail);                         \
                                                                        \
    if ((min > 0 && val < min) || val > max)                            \
        val = defOnFail;                                                \
    val;                                                                \
})

#define READ_UINT8_ARRAY(field, idx, defOnFail) READ_FIELD(uint8_t, field, \
                                                           idx, defOnFail, \
                                                           uint8_t)

void WriteMRAMWODFreq(uint16_t freq)
{
    WRITE_UINT16(WODFrequency, freq);
}
uint16_t ReadMRAMWODFreq(void)
{
    return READ_UINT16(WODFrequency, TAC_TIMER_SAVE_WOD_PERIOD_SECONDS);
}

void WriteMRAMErrWODFreq(uint16_t freq)
{
    WRITE_UINT16(ErrWODFrequency, freq);
}
uint16_t ReadMRAMErrWODFreq(void)
{
    return READ_UINT16(ErrWODFrequency, TAC_TIMER_SAVE_ERRWOD_PERIOD_SECONDS);
}

void WriteMRAMWODMaxFileSize4kBlocks(uint8_t size)
{
    WRITE_UINT8(WODMaxFileSize4kBlocks, size);
}
uint8_t ReadMRAMWODMaxFileSize4kBlocks(void)
{
    return READ_UINT8(WODMaxFileSize4kBlocks,
                      TAC_FILE_SIZE_TO_ROLL_WOD_4K_BLOCKS);
}

void WriteMRAMErrWODMaxFileSize4kBlocks(uint8_t size)
{
    WRITE_UINT8(ERRWODMaxFileSize4kBlocks, size);
}
uint8_t ReadMRAMErrWODMaxFileSize4kBlocks(void)
{
    return READ_UINT8(ERRWODMaxFileSize4kBlocks,
               TAC_FILE_SIZE_TO_ROLL_ERRWOD_4K_BLOCKS);
}

void WriteMRAMResets(uint16_t resets)
{
    WRITE_UINT16(NumberOfResets, resets);
}
uint16_t ReadMRAMResets(void)
{
    return READ_UINT16(NumberOfResets, 1010);
}

void WriteMRAMTimestampResets(uint16_t epoch)
{
    WRITE_UINT16(TimestampResets, epoch);
}
uint16_t ReadMRAMTimestampResets(void)
{
    return READ_UINT16(TimestampResets, 1010);
}

void WriteMinMaxResetSeconds(uint32_t seconds)
{
    WRITE_UINT32(MinMaxResetTimeSecs, seconds)
}
uint32_t ReadMinMaxResetSeconds(void)
{
    return READ_UINT32(MinMaxResetTimeSecs, 0xffffffff);
}

void WriteMinMaxResetEpoch(uint16_t epoch)
{
    WRITE_UINT16(MinMaxResetTimeEpoch, epoch)
}
uint32_t ReadMinMaxResetEpoch(void)
{
    return READ_UINT16(MinMaxResetTimeEpoch, 0xffff);
}

void WriteMRAMEnterAutosafe(uint16_t enter_autosafe)
{
    WRITE_UINT16(AutoSafeEnter, enter_autosafe);
}
uint16_t ReadMRAMEnterAutosafe(void)
{
    return READ_UINT16(AutoSafeEnter, DEFAULT_AUTOSAFE_INTO);
}

void WriteMRAMExitAutosafe(uint16_t exit_autosafe)
{
    WRITE_UINT16(AutoSafeExit, exit_autosafe);
}
uint16_t ReadMRAMExitAutosafe(void)
{
    return READ_UINT16(AutoSafeExit, DEFAULT_AUTOSAFE_OUTOF);
}

void WriteMRAMBoolState(int index, bool newState)
{
    uint8_t val = newState ? 0xff : 0;
    bool NVstat;
    uint8_t value[2] = { val, val };
    size_t offset = offsetof(MRAMmap_t, StatesInMRAM.NonVolatileStates);

    offset += index * sizeof(value);
    NVstat = writeNV(value, 2 * sizeof(value), NVConfigData, offset);
    if (NVstat == FALSE)
        ReportError(MRAMwrite, FALSE, CharString, (int)"NonVolatileStates");
}

bool GetBooleanVal(uint8_t *data)
{
    int safeCount = 0;

    if ((data[0] & 0xf) == 0xf)
        safeCount++;
    if ((data[0] & 0xf0) == 0xf0)
        safeCount++;
    if ((data[1] & 0xf) == 0xf)
        safeCount++;
    if ((data[1] & 0xf0) == 0xf0)
        safeCount++;

    /* If at least three entries agree the value is set, then it is. */
    return (safeCount > 2);
}

bool ReadMRAMBoolState(int index)
{
    bool NVstat;
    uint8_t value[2];
    size_t offset = offsetof(MRAMmap_t, StatesInMRAM.NonVolatileStates);

    offset += index * sizeof(value);
    NVstat = readNV(value, 2 * sizeof(value), NVConfigData, offset);
    if (NVstat == FALSE)
        ReportError(MRAMread, FALSE, CharString, (int)"NonVolatileStates");

    return GetBooleanVal(value);
}

void WriteMRAMSecondsOnOrbit(uint32_t seconds)
{
    WRITE_UINT32(TimeSinceFirstBoot, seconds);
}
uint32_t ReadMRAMSecondsOnOrbit(void)
{
    return READ_UINT32(TimeSinceFirstBoot, 0x7FFFFFF);
}

void WriteMRAMCountdownAfterRelease(uint32_t minutes)
{
    WRITE_UINT32(PostLVTimeout, minutes);
}
uint32_t ReadMRAMCountdownAfterRelease(void)
{
    return READ_UINT32(PostLVTimeout, POST_LAUNCH_WAIT_TIME);
}

void WriteMRAMVersionNumber(void)
{
    uint32_t version = MRAM_VERSION;

    writeNV(&version, sizeof(uint32_t), NVConfigData,
            (int) &(ptr->MRAMVersion1));
    writeNV(&version, sizeof(uint32_t), NVConfigData,
            (int) &(ptr->MRAMVersion2));
}

bool CheckMRAMVersionNumber(void)
{
    uint32_t version1,version2;

    readNV(&version1, sizeof(uint32_t), NVConfigData,
            (int) &(ptr->MRAMVersion1));
    readNV(&version2, sizeof(uint32_t), NVConfigData,
            (int) &(ptr->MRAMVersion2));
    return (version1 == MRAM_VERSION) && (version2 == MRAM_VERSION);
}

void WriteMRAMTimeout(TimeoutType type, uint32_t seconds)
{
    WRITE_UINT32_ARRAY(TimeoutTimes, type, seconds);
}
uint32_t ReadMRAMTimeout(TimeoutType type)
{
    return READ_UINT32_ARRAY(TimeoutTimes, type, 0);
}

void WriteMRAMFreq(uint8_t devnum, uint32_t freq)
{
    WRITE_UINT32_ARRAY(DCTFrequency, devnum, freq);
}
uint32_t ReadMRAMFreq(uint8_t devnum)
{
    return READ_UINT32_ARRAY(DCTFrequency, devnum, DCT_DEFAULT_FREQ[devnum]);
}

void WriteMRAMModulation(uint8_t devnum, radio_modulation mod)
{
    WRITE_UINT8_ARRAY(DCTModulation, devnum, mod);
}
static uint8_t getmrammod(uint8_t devnum)
{
    return READ_UINT8_ARRAY(DCTModulation, devnum,
                            DCT_DEFAULT_MODULATION[devnum]);
}
radio_modulation ReadMRAMModulation(uint8_t devnum)
{
    radio_modulation mod = (radio_modulation) getmrammod(devnum);

    if (!radio_modulation_valid(mod))
        return RADIO_MODULATION_SET(MODULATION_MSK, SPEED_SPECIAL, FEC_NONE);
    return mod;
}

void WriteMRAMPaDAC(uint8_t val)
{
    WRITE_UINT8(DCTPaDAC, val);
}

uint8_t ReadMRAMPaDAC(void)
{
    return READ_UINT8(DCTPaDAC, DCT_DEFAULT_PA_DAC);
}

void WriteMRAMPaPower(uint8_t val)
{
    WRITE_UINT8(DCTPaPower, val);
}
uint8_t ReadMRAMPaPower(void)
{
    return READ_UINT8_RANGE(DCTPaPower, DCT_DEFAULT_PA_POWER, 0, 100);
}

void WriteMRAMHighestFileNumber(uint32_t id)
{
    WRITE_UINT32(HighestFileNumber, id);
}
uint32_t ReadMRAMHighestFileNumber(void)
{
    return READ_UINT32(HighestFileNumber, 0); // default to zero if corrupt
}

void WriteMRAMPBStatusFreq(uint16_t freq)
{
    WRITE_UINT16(PBStatusFrequency, freq);
}
uint16_t ReadMRAMPBStatusFreq(void)
{
    return READ_UINT16(PBStatusFrequency,
                       PB_DEFAULT_TIMER_SEND_STATUS_PERIOD_SECONDS);
}

void WriteMRAMPBClientTimeout(uint16_t freq)
{
    WRITE_UINT16(PBClientTimeout, freq);
}
uint16_t ReadMRAMPBClientTimeout(void)
{
    return READ_UINT16(PBClientTimeout, PB_CLIENT_TIMEOUT_SECONDS);
}

void WriteMRAMFTL0StatusFreq(uint16_t freq)
{
    WRITE_UINT16(FTL0StatusFrequency, freq);
}
uint16_t ReadMRAMFTL0StatusFreq(void)
{
    return READ_UINT16(FTL0StatusFrequency,
                       UPLINK_DEFAULT_TIMER_SEND_STATUS_PERIOD_SECONDS);
}

void WriteMRAMFTL0MaxFileAgeInDays(uint8_t freq)
{
    WRITE_UINT8(FTL0UploadFileMaxAgeInDays, freq);
}
uint16_t ReadMRAMFTL0MaxFileAgeInDays(void)
{
    return READ_UINT8(FTL0UploadFileMaxAgeInDays,
                      FTL0_DEFAULT_MAX_UPLOAD_RECORD_AGE_IN_DAYS);
}

void WriteMRAMTelemFreq(uint16_t freq)
{
    WRITE_UINT16(TelemFrequency, freq);
}
uint16_t ReadMRAMTelemFreq(void) {
    return READ_UINT16(TelemFrequency, TAC_TIMER_SEND_TELEMETRY_PERIOD_SECONDS);
}

void WriteMRAMTimeFreq(uint16_t freq)
{
    WRITE_UINT16(TimeFrequency, freq);
}
uint16_t ReadMRAMTimeFreq(void)
{
    return READ_UINT16(TimeFrequency, TAC_TIMER_SEND_TIME_PERIOD_SECONDS);
}

void WriteMRAMExpFreq(uint16_t freq)
{
    WRITE_UINT16(EXPFrequency, freq);
}
uint16_t ReadMRAMExpFreq(void)
{
    return READ_UINT16(EXPFrequency, TAC_TIMER_SEND_EXP_PERIOD_SECONDS);
}

void WriteMRAMExpMaxFileSize4kBlocks(uint8_t size)
{
    WRITE_UINT8(EXPMaxFileSize4kBlocks, size);
}
uint8_t ReadMRAMExpMaxFileSize4kBlocks(void)
{
    return READ_UINT8(EXPMaxFileSize4kBlocks,
                      TAC_FILE_SIZE_TO_ROLL_EXP_4K_BLOCKS);
}

void WriteMRAMSpacecraftMode(uint8_t size)
{
    WRITE_UINT8(SpacecraftMode, size);
}
uint8_t ReadMRAMSpacecraftMode(void)
{
    return READ_UINT8_RANGE(SpacecraftMode, SpacecraftSafeMode,
                            0, MaxSpacecraftModes - 1);
}

void WriteMRAMLastSpacecraftMode(uint8_t size)
{
    WRITE_UINT8(LastSpacecraftMode, size);
}
uint8_t ReadMRAMLastSpacecraftMode(void)
{
    return READ_UINT8_RANGE(LastSpacecraftMode, SpacecraftSafeMode,
                            0, MaxSpacecraftModes - 1);
}

void WriteMRAMReceiverConfig(uint8_t rxNum, uint8_t val)
{
    WRITE_UINT8_ARRAY(RxChannelConfig, rxNum, val);
}
uint8_t ReadMRAMReceiverConfig(uint8_t rxNum)
{
    return READ_UINT8_ARRAY(RxChannelConfig, rxNum, DCT_DEFAULT_MODE[rxNum]);
}

/*
 * Those are all the read/write routines for the MRAM.  Below are the initialization routines
 */

void SetupMRAMStates(void)
{
    /*
     * These are initialized by preflight init.  That means that these
     * values are the ones that are in MRAM when we first power up in
     * orbit.
     */
    int i;

    WriteMRAMBoolState(StateCommandedSafeMode,true);
    WriteMRAMBoolState(StateAutoSafe,false);
    WriteMRAMBoolState(StateAutoSafeAllow,true);
    WriteMRAMBoolState(StateCommandReceived,false);
    WriteMRAMBoolState(StatePbEnabled,false);
    WriteMRAMBoolState(StateCommandTimeCheck,false);
    WriteMRAMBoolState(StateTransmitInhibit,false); // If the FCC orders a shutdown
    WriteMRAMBoolState(StateNormalRfPowerLevel,false); // False is low power
    WriteMRAMBoolState(StateSafeRfPowerLevel,false);
#ifdef UNDEFINE_BEFORE_FLIGHT
    /*
     * For now the experiment is not in place and causes I2c errors
     */
    WriteMRAMBoolState(StateExp1Enabled,false);
#else
    WriteMRAMBoolState(StateExp1Enabled,true);
#endif

    WriteMRAMBoolState(StateUplinkEnabled,false);
    WriteMRAMBoolState(StateDigiEnabled,false);
    WriteMRAMBoolState(StateTelemBroadcastEnabled,true);
    WriteMRAMBoolState(StateTimeBroadcastEnabled,true);
    WriteMRAMBoolState(StateWodEnabled,true);
    WriteMRAMBoolState(StateErrWodEnabled,false);

    WriteMRAMWODFreq(TAC_TIMER_SAVE_WOD_PERIOD_SECONDS);
    WriteMRAMWODMaxFileSize4kBlocks(TAC_FILE_SIZE_TO_ROLL_WOD_4K_BLOCKS);
    WriteMRAMErrWODFreq(TAC_TIMER_SAVE_ERRWOD_PERIOD_SECONDS);
    WriteMRAMErrWODMaxFileSize4kBlocks(TAC_FILE_SIZE_TO_ROLL_ERRWOD_4K_BLOCKS);
    initSecondsInOrbit(); //Must use this to prevent an update from resetting the in orbit time
    WriteMRAMEnterAutosafe(DEFAULT_AUTOSAFE_INTO);
    WriteMRAMExitAutosafe(DEFAULT_AUTOSAFE_OUTOF);

    /*
     * Start the file system at file 1, so the highest file number is
     * zero.  File Id 0 is reserved and sent when a station does not
     * have a file to upload.
     */
    WriteMRAMHighestFileNumber(0);
    WriteMRAMPBStatusFreq(PB_DEFAULT_TIMER_SEND_STATUS_PERIOD_SECONDS);
    WriteMRAMPBClientTimeout(PB_CLIENT_TIMEOUT_SECONDS);
    WriteMRAMFTL0StatusFreq(UPLINK_DEFAULT_TIMER_SEND_STATUS_PERIOD_SECONDS);
    WriteMRAMFTL0MaxFileAgeInDays(FTL0_DEFAULT_MAX_UPLOAD_RECORD_AGE_IN_DAYS);
    WriteMRAMTelemFreq(TAC_TIMER_SEND_TELEMETRY_PERIOD_SECONDS);
    WriteMRAMTimeFreq(TAC_TIMER_SEND_TIME_PERIOD_SECONDS);
    WriteMRAMExpFreq(TAC_TIMER_SEND_EXP_PERIOD_SECONDS);
    WriteMRAMExpMaxFileSize4kBlocks(TAC_FILE_SIZE_TO_ROLL_EXP_4K_BLOCKS);
    WriteMRAMSpacecraftMode(SpacecraftSafeMode);
    WriteMRAMLastSpacecraftMode(SpacecraftSafeMode);

    for(i = 0; i < NUM_CHANNELS; i++)
        WriteMRAMModulation(i, DCT_DEFAULT_MODULATION[i]);

    /*
     * ##### These are like 'set internal schedule' but sets relative
             to startup, not to current time.
     */
    /*
     * TODO - these are written here but it seems that the MRAM read
     * routines are never called and these are not legacy code...
     */
    WriteMRAMTimeout(NoCommandTimeout,NO_COMMAND_TIMEOUT);
    /* We start out with time turned off, so there is no timeout */
    WriteMRAMTimeout(NoTimeCommandTimeout,TIMEOUT_NONE);
    WriteMRAMTimeout(MinMaxResetTimeout,MIN_MAX_CLEAR_SECONDS);
    WriteMRAMCountdownAfterRelease(POST_LAUNCH_WAIT_TIME);

    if(ReadMRAMCountdownAfterRelease() != POST_LAUNCH_WAIT_TIME) {
        debug_print("POST LAUNCH TIME NOT SET!");
    } else {
        debug_print("Post Launch Time Set to %d minutes",
                    POST_LAUNCH_WAIT_TIME);
    }

    /* ##### End block of legacy variables that are not currently used. */
}

void IHUInitSaved(void){
    /*
     * This initializes the MRAM that has to happen with a new IHU, but which
     * we don't want to change each time we do a preflight init.  This sets them to a default
     * value that has to be tweaked for each processor (or each DCT in this case)
     */
    uint8_t i;

    for(i = 0; i < NUM_CHANNELS; i++)
        WriteMRAMFreq(i, DCT_DEFAULT_FREQ[i]);
    WriteMRAMPaDAC(DCT_DEFAULT_PA_DAC);
    WriteMRAMPaPower(DCT_DEFAULT_PA_POWER);
}

/**
 * This initializes the MRAM values that we want to setup ready for flight
 */
int SetupMRAM(outf *outf)
{
    uint32_t size = getSizeNV(NVConfigData); /* Will initialize. */

    if (red_umount("/") == -1) {
        outp(outf, "Unable to unmount filesystem: %s\n",
               red_strerror(red_errno));
    } else {
        outp(outf, "Filesystem unmounted\n");
        if (red_format("/") == -1) {
            outp(outf, "Unable to format filesystem: %s\n",
                   red_strerror(red_errno));
        } else {
            outp(outf, "Filesystem formatted\n");
            if (red_mount("/") == -1) {
                outp(outf, "Unable to mount filesystem: %s\n",
                       red_strerror(red_errno));
            } else {
                outp(outf, "Filesystem mounted and default folders created\n");
                // Create the base folders
                dir_check_folders();
            }
        }
    }

    dir_load(); // this will clear the existing dir, if any, and load the empty dir

    SetupMRAMStates(); //This should be first.  It might overwrite part of MRAM.
    outp(outf, "Set to start in safe mode\n");
    outp(outf, "PB, Uplink, Digi variables disabled. Broadcast periods set to defaults.\n");
    outp(outf, "Next File number set to 0\n");

    // Clear sets reset time to THIS epoch.  We need preflight init epoch
    WriteMinMaxResetSeconds(0);
    WriteMinMaxResetEpoch(0);
    tac_clear_minmax();
    outp(outf, "Telemetry min/max in MRAM initialized\n");

    InitResetCnt();
    outp(outf, "Reset Count set to 0\n");

    // Zero out FileUploadsTable
    ftl0_clear_upload_table();

//    SaveAcrossReset.errorInfo.nonFatalErrorCount = 0;
//    outp(outf, "Nonfatal error count zeroed\n");

    //POST_CalculateAndSaveCRC(); /* Initialize correct Flash CRC */
    outp(outf, "CRC calculated for init code and full code (TBD)\n");

    WriteMRAMVersionNumber();
    outp(outf, "MRAM Version Number Initialized\n");
    outp(outf, "MRAM config partition size is %d bytes\n",
         getSizeNV(NVConfigData));
    outp(outf, "MRAM file partition 1 size is %d\n", getSizeNV(NVFileSystem));
    if(size < sizeof(MRAMmap_t)){
        outp(outf, "!!!Not enough MRAM in this IHU!!!");
    }

    return size;
}

