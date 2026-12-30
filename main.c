/*
 * main.c
 *
 *  Created on: Feb 26, 2019
 *      Author: burns
 *  Updated with WD Code Oct 10, 2019 R.Gopstein
 */


#define MAIN_FUNCTION
/* Common headers */

#include <pacsat.h>
#include <stdarg.h>
#include "sys_common.h"
#include "system.h"
#include "sys_core.h"
#include "gio.h"
#include "pinmux.h"
#include "spi.h"
#include "acp.h"
#include "het.h"
#include "i2c.h"
#include "sci.h"
#include "can.h"
#include "rti.h"
#include "adc.h"
#include "adc_proc.h"
#include "FreeRTOS.h"
#include "os_task.h"
#include "mram.h"
#include "ADS7828.h"
#include "ax5043.h"

//Flight software headers
#include "TMS570Hardware.h"
#include "MET.h"
#include "radio.h"
#include "serialDriver.h"
#include "spiDriver.h"
#include "i2cDriver.h"
#include "I2cPoll.h"
#include "gpioDriver.h"
#include "Max31331Rtc.h"
#include "ConsoleTask.h"
#include "command_handler.h"
#include "canDriver.h"
#include "IOTask.h"
#include "TxTask.h"
#include "RxTask.h"
#include "Ax25Task.h"
#include "PbTask.h"
#include "UplinkTask.h"
#include "TelemAndControlTask.h"
#include "pacsat_dir.h"
#include "hardwareConfig.h"
//#include "TelemetryRadio.h"
#include "RTISetup.h"
#include "nonvol.h"
#include "Max31725Temp.h"
#include "GPIO9539.h"
#include "errors.h"
#include "nonvolManagement.h"
#include "consoleRoutines.h"
#include "redposix.h"
#include "reg_sci.h"

/* Only needed for test routines */
#include "ax25_util.h"


#define FLIPBITS(x) (               \
        ((x & 0x80) >> 7) | ((x & 0x01) << 7) |    \
        ((x & 0x40) >> 5) | ((x & 0x02) << 5) |    \
        ((x & 0x20) >> 3) | ((x & 0x04) << 3) |    \
        ((x & 0x10) >> 1) | ((x & 0x08) << 1))

//Forward routine
void ConsoleTask(void *pvParameters);

//Global Variables Definitions (these are declared in pacsat.h or another header file where they are required)
QueueHandle_t xRxPacketQueue; /* RTOS Queue for packets received by the RX (AX25 Data Link) */
QueueHandle_t xRxEventQueue; /* RTOS Queue for events received by the AX25 Data Link */
QueueHandle_t xPbPacketQueue; /* RTOS Queue for packets received and sent to the PB task */
QueueHandle_t xUplinkEventQueue; /* RTOS Queue for events received and sent to the UPLINK task */
QueueHandle_t xTxPacketQueue; /* RTOS Queue for packets sent to the TX */
QueueHandle_t xIFrameQueue[NUM_RX_CHANNELS]; /* RTOS Queues for Data IFrames sent from Uplink to AX25 Data Link */
//bool rate_9600; /* The rate for the AX25 link.  Loaded from MRAM.  */
bool CANPrintTelemetry,CANPrintCoord,CANPrintCommands,CANPrintAny,CANPrintCount,CANPrintErrors,CANPrintEttus;
bool monitorTxPackets, monitorRxPackets, monitorRSSI, monitor_raw;
uint8_t spacecraftMode = SpacecraftSafeMode;
uint8_t lastSpacecraftMode = SpacecraftSafeMode;

bool time_valid;

/*
 * Diagnostic payload pieces for each processor
 */

int currentStandbyDiagIndex=0,currentLegacyDiagIndex=0;

//Module variables
static volatile bool i2cSCDWait=true,i2cRxWait=false;
static volatile uint32_t interruptBits = 0;

bool JustReleasedFromBooster;
bool AllTasksStarted = false,CoordinationMessageReceived = false,SimDoppler=false;
resetMemory_t tempPrintReset;

/* Bootstrap vector pointer. */
extern uint32_t resetEntry;
uint32_t *int_vec_ptr __attribute__((section(".vecptr")));

#define MAX_TASKS 10
#define STACK_FILL 0xdeadbeef
struct task_info {
    const char *name;
    uint16_t stack_size;
    TaskHandle_t task;
} task_stacks[MAX_TASKS];

static void
task_create(void fn(void *), const char * const name, uint16_t stack_size,
            UBaseType_t priority)
{
    unsigned int tsk;
    TaskHandle_t *taskptr = NULL;

    for (tsk = 0; tsk < MAX_TASKS; tsk++) {
        if (!task_stacks[tsk].name) {
            task_stacks[tsk].name = name;
            task_stacks[tsk].stack_size = stack_size;
            taskptr = &task_stacks[tsk].task;
            break;
        }
    }

    xTaskCreate(fn, name, stack_size, NULL, priority, taskptr);
}

int
get_stack_usage(unsigned int tsk, const char ** const name,
                uint32_t *size, uint32_t *usage)
{
    unsigned int freespace;

    if (tsk >= MAX_TASKS || !task_stacks[tsk].name)
        return -1;
    *name = task_stacks[tsk].name;
    *size = task_stacks[tsk].stack_size * sizeof(StackType_t);
    freespace = uxTaskGetStackHighWaterMark(task_stacks[tsk].task);
    *usage = *size - (freespace * sizeof(StackType_t));
    return 0;
}

void startup(void)
{
    Gpio_Use gpion;

    int_vec_ptr = &resetEntry;

    /*
     * Start of by doing a bunch of HalCoGen routine initializations.
     * In most cases, this still will require Golf Driver inits after
     * the OS starts, but in many cases, the IO will work before the
     * OS starts.
     */
#ifndef UNDEFINE_BEFORE_FLIGHT
#error Be sure to enable self test in processor
#endif
    InitErrors();
    gioInit();
    muxInit();
    sciInit();
    // No interrupts before we start the OS
    sciDisableNotification(sciREG,SCI_TX_INT | SCI_RX_INT);
    sciSetBaudrate(sciREG, COM2_BAUD);

    // Initialize all GPIOs.  Ones with special handling can override this later.
    for (gpion = (Gpio_Use) 0; gpion < NumberOfGPIOs; gpion++)
        GPIOEzInit(gpion);
    GPIOToggle(LED1);

    sciSend(sciREG, 38, "Starting a test on the SCI register\r\n");

    /*
     * This strange looking piece of code attempts to correct for a
     * latch up issue on the AX5043 and other SPI select lines.  See
     * the comment in drivers/src/gpiDriver.c above
     * AX5043_Rx1_Selector for details.  The print above provides
     * enough delay for the latch up to go away.
     */
    GPIOSetOff(AX5043_Tx_Sel);
    GPIOSetOff(AX5043_Rx1_Sel);
#ifdef AFSK_HARDWARE
    GPIOSetOff(AX5043_Rx2_Sel);
    GPIOSetOff(AX5043_Rx3_Sel);
    GPIOSetOff(AX5043_Rx4_Sel);
#ifdef AFSK_HARDWARE3
    GPIOSetOff(TX_DAC_Sel);
    GPIOSetOff(Ant_Sel);
#endif
#endif

    i2cInit();
    spiInit();
    adcInit();
    canInit();
#ifdef AFSK_HARDWARE
    hetInit();
#endif

    /*
     * A few things need to be started and initialized via HAL
     * routines before we get the OS and drivers running.  Here, SPI
     * chip select gios require their direction to be set and raised
     * to high (not selected)
     */
    //MRAM

    /*
     * RTI is used by FreeRTOS as its clock and also by the watchdog
     * as its counter.  FreeRTOS uses counter 0, compare 0 for its
     * interrupt.  Let's start the counter here.  We'll start the
     * compare interrupt when FreeRTOS wants it (in os_port.c)
     */
    rtiInit();
    rtiStartCounter(rtiCOUNTER_BLOCK0);

    i2c_init();
#ifdef AFSK_HARDWARE
    canInit();
#endif

    /*
     * Many of the devices that are working now only via the HalCoGen
     * routines still use interrupt...  they just don't use any of the
     * OS features till later.
     */

    _enable_interrupt_();
#ifdef LAUNCHPAD_HARDWARE
#ifdef HET
    HetUARTSetBaudrate(hetRAM1,COM1_BAUD);
#endif
    /* Serial port and LEDs */
    hetREG1->DIR=0x00000017; //We want them to start out as output, I suppose.
    hetREG1->DOUT=0x00000017;
#endif

#ifdef AFSK_HARDWARE
    /* Just turn on the main 5043 power for now. */
    GPIOSetOn(AX5043Power);

#ifdef AFSK_HARDWARE3
    /* Turn on the antenna control processor. */
    GPIOSetOn(Ant_Power);
#endif

    /* Turn on the LNA.  FIXME - do this when necessary. */
    GPIOSetOn(LNAPower);

    /* Start off with power measurements on. */
    GPIOSetOn(MeasurePower);

    /* Turn this on if there is no other board. */
    if (!GPIOIsOn(OtherPresense))
        GPIOSetOn(ImActive);
#endif

    task_create(ConsoleTask, "Console", CONSOLE_STACK_SIZE, CONSOLE_PRIORITY);

    // This doesn't actually run until the scheduler starts.  Run it
    // all the time to reset the HW WD
    StartWatchdogTimer();
#ifdef WATCHDOG_ENABLE
    /*
     * start up the watchdog - relies on CheckAndResetWatchdogs
     * running faster than timeout.
     */
    InitWatchdog();
#endif

    /*
     * Here is the end of the first part of initialization.  Now we
     * get the OS running.  We will be creating a single task right
     * now, and we will then start the OS.  When that task runs, it
     * will create the other required tasks, use the clock to wait in
     * orbit after first release from the LV, and open antennas as
     * required.
     *
     * This scheme allows us to be sure that the tasks have
     * pre-conditions met (like having other tasks running or
     * otherwise requiring the OS) for their initialization.
     */

    /* Start the tasks and timer running. */
    vTaskStartScheduler();
    // We won't be returning here.  Continue in Console Task below
    while (1); // Just in case, this will hit the watchdog

}

void ConsoleTask(void *pvParameters)
{
    bool haveWaited, umbilicalAttached;
    //todo: Fix charger when we get that line in V1.2
    //GPIOInit(WatchdogFeed,NO_TASK,NO_MESSAGE);

    // This is started before MET and other tasks so just reporting in
    // does not help
    ResetAllWatchdogs();

    //debug_print("Starting console task\n");
    /*
     * Now we have an OS going, so we call the init routines, which
     * use OS structures like semaphores and queues.
     */

    SerialInitPort(COM1, COM1_BAUD, 10, 10); //Max of 38400 for the moment
    SerialInitPort(COM2, COM2_BAUD, 10, 10);

    init_adc_proc();

    /* Do before SPI, ACP and CAN. */
    init_IOTask();

    CANInit();

    // Initialize the SPI driver for our SPI devices

    // First receiver is always present
    SPIInit(Rx1AX5043Dev);
#ifndef LAUNCHPAD_HARDWARE
    SPIInit(Rx2AX5043Dev);
    SPIInit(Rx3AX5043Dev);
    SPIInit(Rx4AX5043Dev);
#ifdef AFSK_HARDWARE3
    SPIInit(TxDACDev); // The DAC that controls PA output
    SPIInit(SPIACPDev); // The Antenna Control Processor
    acp_init();
#endif
#endif
    SPIInit(TxAX5043Dev); // This is the transmitter on UHF
    SPIInit(MRAM0Dev);
    SPIInit(MRAM1Dev);
    SPIInit(MRAM2Dev);
    SPIInit(MRAM3Dev);
    if (initMRAM(false) == -1) {
        debug_print("MRAM NOT SETUP - Full re-init\n");
        initMRAM(true); //Init this thing from scratch (address size, data size, partitions etc)
        IHUInitSaved(); //Init stuff that we won't want to change on reboot
        SetupMRAM(&printf_outf); //Init stuff that changes (epoch number etc)
#ifdef DEBUG
        WriteMRAMBoolState(StateInOrbit,true); // Don't get confused by in orbit state!
#endif
    }
    /* Before we start up, initialize the spacecraft mode from MRAM */
    inhibitTransmit = ReadMRAMBoolState(StateTransmitInhibit);

    lastSpacecraftMode = ReadMRAMLastSpacecraftMode();
    spacecraftMode = ReadMRAMSpacecraftMode();
    if (spacecraftMode == SpacecraftScienceMode)
        setSpacecraftMode((SpacecraftMode_t)ReadMRAMLastSpacecraftMode());
    printf("Starting in Mode: %s\n", getSpacecraftModeStr());

    initMET();

    /* Poll the I2C devices to see which are working.
     * This also calls the init routine for the temperature device */
    I2CDevicePoll();

    /*
     * The rest of the code in the Console task that is in this module is just testing devices.
     * This is likely to disappear after we are comfortable with the stability of everything.
     */

    ResetAllWatchdogs(); // We waited a bit; better make sure the WDs are happy
//    printID(&printf_outf);

    if (red_init() == -1) {
        printf("Unable to initialize filesystem: %s\n",
               red_strerror(red_errno));
    } else {
        if (red_mount("/") == -1) {
            if (red_errno == RED_EIO) {
                printf("Filesystem mount failed due to corruption, reformatting\n");
                if (red_format("/") == -1) {
                    printf("Unable to format filesystem: %s\n",
                           red_strerror(red_errno));
                } if (red_mount("/") == -1) {
                    printf("Mount after format failed, filesystem broken: %s\n",
                           red_strerror(red_errno));
                }
            } else {
                printf("Unable to mount filesystem: %s\n",
                       red_strerror(red_errno));
            }
        }
    }

    /*
     * Time to wait for the post-release timer if we have to
     */
    haveWaited = ReadMRAMBoolState(StateInOrbit);
    umbilicalAttached = true;
    //todo:  Include this when the line is ready chargerAttached=GPIOIsOn(UmbilicalAttached);

    if(umbilicalAttached){
        // We are on the ground, so don't force the wait.  Just
        // set the have waited (AKA in orbit) flag and go on.
        if(!haveWaited){
            printf("Umbilical connected but InOrbit flag false.  Setting the flag, not waiting or deploying\n");
        }
        haveWaited = true;
        WriteMRAMBoolState(StateInOrbit,true); // The umbilical was connected so cancel the wait
    }
#if 0 //def UNDEFINE_BEFORE_FLIGHT
    if(!CheckMRAMVersionNumber()){
        printf("MRAM format has changed.  Skipping possible waits and antenna deploy\n");
        haveWaited = true;
    }
#endif


#if 1
    /* Load the directory from MRAM and perform some integrity checks */
    int32_t ret = dir_check_folders();
    if (ret == -1) {
        debug_print("ERROR: Could not create the needed folders in MRAM\n");
        // bad but we can probably carry on sending telemetry - log this error
        ReportError(REDFSIOerror, FALSE, CharString,
                     (int)"ERROR: Could not create the needed folders in MRAM");
    }
    int rc = dir_load();
    if (rc != TRUE) {
        debug_print("ERROR: Could not load the directory from MRAM\n");
        // bad, but carry on sending telemetry and waiting for commands - log this error
        ReportError(REDFSIOerror, FALSE, CharString,
             (int)"ERROR: Could not load directory from MRAM");
    }

    ax5043_init();

    task_create(IOTask, "IOTask", IO_STACK_SIZE, IO_PRIORITY);

#ifdef DEBUG
    /*
     * This code creates a baseline of the number of times the idle
     * callback gets called when nothing is happening.  It's counted
     * in the IOTask, so that has to be running, but it won't do
     * anything but count these.
     */
    do {
        uint32_t last_idle_time;
        uint32_t c;

        vTaskDelay(CENTISECONDS(10));
        last_idle_time = idle_counter;
        for (c = 0; c < 10; c++) {
            ResetAllWatchdogs();
            vTaskDelay(CENTISECONDS(10));
        }
        base_idle_time = idle_counter - last_idle_time;
    } while(0);
#endif

    task_create(RxTask, "RxTask", RX_STACK_SIZE, RX_PRIORITY);
    task_create(Ax25Task, "Ax25Task", AX25_STACK_SIZE, AX25_PRIORITY);
    task_create(PbTask, "PbTask", PB_STACK_SIZE, PB_PRIORITY);
    task_create(UplinkTask, "UplinkTask", UPLINK_STACK_SIZE, UPLINK_PRIORITY);
    task_create(TxTask, "TxTask", TX_STACK_SIZE, TX_PRIORITY);
    task_create(TelemAndControlTask, "Telem and Control Task",
                TELEMETRY_STACK_SIZE, TELEMETRY_PRIORITY);
#endif
    //AlertFlashingWait(CENTISECONDS(50),CENTISECONDS(10),CENTISECONDS(3));
    AllTasksStarted = true;
    StartStableCount();

    bool rtc = InitRtc31331();
    if (rtc == FALSE) {
        debug_print("*** NO 31331 RTC: SET THE UNIX TIME BEFORE UPLOADING ANY TEST FILES ***\n");
    } else {
        //debug_print("31331 RTC detected\n");
        uint32_t utime = 0;
        rtc = GetRtcTime31331(&utime);
        if (!rtc) {
            debug_print("*** Unable to get RTC time, it's probably invalid.\n");
        } else {
            setUnixTime(utime);
            time_valid = true;
        }
    }

    printID(&printf_outf);

    // Now head off to do the real work of the console task
    RealConsoleTask();
}

/* Next memory address we need to scrub. */
#include <reg_tcram.h>
static size_t next_scrub_addr = RAM_START;

volatile uint32_t ram_ecc_errors;


/* Counts idle entries, overflows at MAX_UINT. */
volatile uint32_t idle_counter;

void vApplicationIdleHook()
{
    uint32_t ram_err_count1, ram_err_count2;
    volatile uint32_t *scrub;
    volatile uint32_t val;

    idle_counter++;

    ReportToWatchdog(IdleWD);

#if 0
    /* Go standby in idle state, reduces power a bit. */
    asm volatile (" wfi");
#else
    /* Scrub a memory address on every idle call. */
    scrub = (uint32_t *) next_scrub_addr;
    /*
     * This could be optimized to only fetch one depending on the RAM
     * region we are accessing, but there is no documentation I can
     * find saying where specifically tcram1 and tcram2 are, and I
     * don't want to guess.
     */
    ram_err_count1 = tcram1REG->RAMOCCUR;
    ram_err_count2 = tcram2REG->RAMOCCUR;
    val = *scrub;
    if (ram_err_count1 != tcram1REG->RAMOCCUR ||
                ram_err_count2 != tcram2REG->RAMOCCUR) {
        /*
         * We probably got an error.  Re-read the data, then write it
         * back to clean up the RAM address.  We want interrupts off
         * because we don't want anything to be able to change the
         * data while we do this.  But turning off interrupts is
         * somewhat expensive, so we don't want to do it every time.
         * We might occasionally run this part and the RAM error was
         * elsewhere because of an interrupt, but that's still much
         * better than turning off interrupts every time.
         */
        taskDISABLE_INTERRUPTS();
        val = *scrub;
        *scrub = val;
        taskENABLE_INTERRUPTS();
        ram_ecc_errors++;
    }
    next_scrub_addr += sizeof(size_t);
    if (next_scrub_addr >= RAM_END)
        next_scrub_addr = RAM_START;
#endif
}

#ifdef DEBUG

void vApplicationMallocFailedHook(void)
{
    printf("Malloc Failed.  Heap is too small?  Current heap available is 0x%x\n",
           xPortGetFreeHeapSize());
    while (1)
        taskYIELD();
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *taskName)
{
    printf("Stack overflow in task %s\n", taskName);
    while(1)
        taskYIELD();
}

#endif
