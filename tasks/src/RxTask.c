/*
 * RxTask.c
 *
 *  Created on: Dec 1, 2022
 *      Author: Chris E. Thompson, G0KLA
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>
 *
 */

#include "hardwareConfig.h"
#include "RxTask.h"
#include "nonvolManagement.h"
#include "FreeRTOS.h"
#include "os_task.h"

#include "radio.h"
#include "ax5043.h"
#include "Ax25Task.h"
#include "ax25_util.h"

/* Forward declarations */
static bool process_fifo(rfchan chan);
static void rx_irq_handler(void *handler_data);

#define ADJ_RX_RSSI_THRESHOLD (RX_RSSI_THRESHOLD + 255)


/*
 * Interrupt handling for each AX5043.  If an interrupt comes in,
 * rx_ready is set for that AX5043 and the RxTask is woken with
 * RxFIFOReady.
 */
static volatile uint8_t rx_ready[NUM_RX_CHANNELS];
const static struct gpio_irq_info rx_gpio_info[NUM_RX_CHANNELS] = {
    { rx_irq_handler, (void *) (uintptr_t) 0 },
#if NUM_RX_CHANNELS == 4
    { rx_irq_handler, (void *) (uintptr_t) 1 },
    { rx_irq_handler, (void *) (uintptr_t) 2 },
    { rx_irq_handler, (void *) (uintptr_t) 3 },
#endif
};
static xSemaphoreHandle RxFIFOReady;

static void rx_irq_handler(void *handler_data)
{
    unsigned int rxnum = (uintptr_t) handler_data;
    BaseType_t higherPrioTaskWoken;

    rx_ready[rxnum] = 1;
    xSemaphoreGiveFromISR(RxFIFOReady, &higherPrioTaskWoken);
}

portTASK_FUNCTION_PROTO(RxTask, pvParameters)
{
    rfchan chan;

    vTaskSetApplicationTaskTag((xTaskHandle) 0, (pdTASK_HOOK_CODE)RxTaskWD);
    ResetAllWatchdogs();
//    printf("Initializing Rx\n");

    /* These are defined in pacsat.h, declared here */
    xRxPacketQueue = xQueueCreate(RX_PACKET_QUEUE_LEN, sizeof(rx_radio_buffer_t));
    xRxEventQueue = xQueueCreate(RX_EVENT_QUEUE_LEN, sizeof(AX25_event_t));
    xPbPacketQueue = xQueueCreate(PB_PACKET_QUEUE_LEN, sizeof(rx_radio_buffer_t));
    xUplinkEventQueue = xQueueCreate(UPLINK_PACKET_QUEUE_LEN,
                                     sizeof(AX25_event_t));

    if (xRxPacketQueue == NULL) {
        /*
         * The queue could not be created.  This is fatal and should
         * only happen in test if we are short of memory at startup
         */
        debug_print("FATAL ERROR: Could not create RX Packet Queue\n");
        ReportError(RTOSfailure, FALSE, CharString,
                    (int)"RxTask: ERROR: Could not create RX Packet Queue");

    }
    if (xRxEventQueue == NULL) {
        /*
         * The queue could not be created.  This is fatal and should
         * only happen in test if we are short of memory at startup
         */
        debug_print("FATAL ERROR: Could not create RX Event Queue\n");
        ReportError(RTOSfailure, FALSE, CharString,
                    (int)"RxTask: ERROR: Could not create RX Event Queue");
    }
    if (xPbPacketQueue == NULL) {
        /*
         * The queue could not be created.  This is fatal and should
         * only happen in test if we are short of memory at startup
         */
        debug_print("FATAL ERROR: Could not create PB Packet Queue\n");
        ReportError(RTOSfailure, FALSE, CharString,
                    (int)"RxTask: ERROR: Could not create PB Packet Queue");
    }
    if (xUplinkEventQueue == NULL) {
        /*
         * The queue could not be created.  This is fatal and should
         * only happen in test if we are short of memory at startup
         */
        debug_print("FATAL ERROR: Could not create UPLINK Packet Queue\n");
        ReportError(RTOSfailure, FALSE, CharString,
                    (int)"RxTask: ERROR: Could not create Uplink Packet Queue");

    }

    vSemaphoreCreateBinary(RxFIFOReady);

    GPIOInit(AX5043_Rx1_Interrupt, &rx_gpio_info[0]);
#if NUM_RX_CHANNELS == 4
    GPIOInit(AX5043_Rx2_Interrupt, &rx_gpio_info[1]);
    GPIOInit(AX5043_Rx3_Interrupt, &rx_gpio_info[2]);
    GPIOInit(AX5043_Rx4_Interrupt, &rx_gpio_info[3]);
#endif

    /* Initialize the Radio RX */
    for (chan = FIRST_RX_CHANNEL; chan <= LAST_RX_CHANNEL; chan++) {
#ifdef BLINKY_HARDWARE
        if (chan == 1) {
            stop_chan(1); // dev1 is broken on blinky.
            continue;
        }
#endif
        start_rx(chan, ReadMRAMFreq(chan), ReadMRAMModulation(chan));
    }

    while (true) {
        ReportToWatchdog(CurrentTaskWD);
        // This is triggered when there is RX data in a FIFO
        xSemaphoreTake(RxFIFOReady, CENTISECONDS(10));
        ReportToWatchdog(CurrentTaskWD);
        GPIOSetOff(LED2);

        if (monitorRSSI) {
#ifdef DEBUG
	    rfchan chan;

            for (chan = FIRST_RX_CHANNEL; chan <= LAST_RX_CHANNEL; chan++) {
                uint8_t rssi;

                // this magic value is supposed to be above the background
                // noise, so we only see actual transmissions
                rssi = get_rssi(chan);
                if (rssi > ADJ_RX_RSSI_THRESHOLD) {
                    int16_t dbm = rssi - 255;
                    uint8_t agc = (int8_t) ax5043ReadReg(chan,
                                                         AX5043_AGCCOUNTER);

                    debug_print("RSSI-%d: %d dBm agc %d\n", chan, dbm, agc);
                }
            }
#endif

#if 0
            // FRAMING Pkt start bit detected - will print 128
            debug_print("FRMRX: %d   ",
                        ax5043ReadReg(chan, AX5043_FRAMING) & 0x80);
            // Radio State bits 0-3
            debug_print("RADIO: %d ",
                        ax5043ReadReg(chan, AX5043_RADIOSTATE) & 0xF);
#endif
        }

        for (chan = 0; chan < NUM_RX_CHANNELS; chan++) {
            if (rx_ready[chan]) {
                rx_ready[chan] = 0;
                while (process_fifo(FIRST_RX_CHANNEL + chan))
                    ;
            }
        }
    }
}

static void
print_raw_packet(const char *str, uint8_t *data, unsigned int len)
{
    unsigned int i;

    printf("%s RAW:", str);
    for (i = 0; i < len; i++)
        printf(" %2.2x", data[i]);
    printf("\n");
}

static rx_radio_buffer_t rxbufs[NUM_RX_CHANNELS];

static void handle_fifo_data(rfchan chan, uint8_t fifo_flags, uint8_t len)
{
    unsigned int i;
    rx_radio_buffer_t *rxb = &rxbufs[chan];

    if (fifo_flags & AX5043_QUEUE_PKTSTART_FLAG)
        /* New packet. */
        rxb->len = 0;

    for (i = 0; i < len; i++) {
        if (rxb->len < sizeof(rxb->bytes))
            rxb->bytes[rxb->len] = ax5043ReadReg(chan, AX5043_FIFODATA);
        rxb->len++;
    }

    //debug_print("FIFO CMD:%d LEN:%d FLAGS:%x\n",fifo_cmd,len, fifo_flags);
    if (fifo_flags & AX5043_RECV_FLAG_ERR_MASK) {
        /*
         * Note that only "too large packet" errors are enabled here.
         * TODO - We should probably count those.
         */
        if (monitorRxPackets) {
            char rx_str[10];
            debug_print("ERROR in received FIFO Flags: %x %d\n",
                        fifo_flags, len);

            snprintf(rx_str, sizeof(rx_str), "RX[%d]", chan);
            print_raw_packet(rx_str, rxb->bytes, rxb->len);
        }
        return;
    }

    if (!(fifo_flags & AX5043_QUEUE_PKTEND_FLAG))
        /* Not the end of the packet, more to come. */
        return;

    if (rxb->len < 2)
        /* TODO - might want to count too short packets. */
        /* CRC should be there. */
        return;

    rxb->len -= 2; // Remove the CRC, flags are already gone.

    /*
     * Note that we may not have the CRC bytes in the packet data if
     * the packet was 255 bytes + CRC.  That's ok, we don't need them.
     */

    if (rxb->len > sizeof(rxb->bytes))
        /* TODO - might want to count too long packets. */
        return;

    if (monitorRxPackets) {
        char rx_str[10];

        snprintf(rx_str, sizeof(rx_str), "RX[%d]", chan);
        if (monitor_raw)
            print_raw_packet(rx_str, rxb->bytes, rxb->len);
        else
            print_packet(rx_str, rxb->bytes, rxb->len);
    }

    // Store the channel here - same as device id
    rxb->channel = chan;

    /*
     * Add to the queue and wait for 100ms to see if space
     * is available
     */
    BaseType_t xStatus = xQueueSendToBack(xRxPacketQueue, rxb,
                                          CENTISECONDS(10));
    if (xStatus != pdPASS) {
        /*
         * The send operation could not complete because
         * the queue was full
         */
        debug_print("RX QUEUE FULL: Could not add to Packet Queue\n");
        ReportError(TxPacketDropped, FALSE, CharString,
                    (int)"AX25: ERROR: RX Packet QUEUE FULL");
    }
}

static bool process_fifo(rfchan chan)
{
    uint8_t fifo_cmd, fifo_flags, len;

    if (!rx_working(chan)) {
        debug_print("AX5043 Interrupt in pwrmode: %02x\n",
                    ax5043ReadReg(chan, AX5043_PWRMODE));
        return false;
    }

    if (monitorRxPackets)
        debug_print("RX channel: %d Interrupt while in FULL_RX mode\n", chan);

    if ((ax5043ReadReg(chan, AX5043_FIFOSTAT) & 0x01) == 1) {
        // FIFO empty
        if (monitorRxPackets)
            debug_print("FIFO Empty\n");
        return false;
    }

    //printf("IRQREQUEST1: %02x\n", ax5043ReadReg(AX5043_IRQREQUEST1));
    //printf("IRQREQUEST0: %02x\n", ax5043ReadReg(AX5043_IRQREQUEST0));
    //printf("FIFOSTAT: %02x\n", ax5043ReadReg(AX5043_FIFOSTAT));

    fifo_cmd = ax5043ReadReg(chan, AX5043_FIFODATA);
    // top 3 bits encode payload length
    len = (fifo_cmd & 0xE0) >> 5;

    if (len == 7)
        // 7 means length in next byte
        len = ax5043ReadReg(chan, AX5043_FIFODATA);
    fifo_cmd &= 0x1F;
    /*
     * Note that the length byte and header byte are not
     * included in the length of the packet but length does
     * include the flag byte.
     */
    // read command
    fifo_flags = ax5043ReadReg(chan, AX5043_FIFODATA);
    len--;

    if (fifo_cmd == AX5043_FIFOCMD_DATA) {
        GPIOSetOn(LED2);
        handle_fifo_data(chan, fifo_flags, len);
    } else if (monitorRxPackets) {
        debug_print("FIFO MESSAGE: %x LEN:%d FLAGS: %x\n", fifo_cmd, len,
                    fifo_flags);
    }

    return true;
}
