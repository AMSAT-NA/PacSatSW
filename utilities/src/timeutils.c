/*
 * timeutils.c
 *
 * Utilities for handling time, currently only providing shims for
 * reliance-edge.
 */

#include <stdint.h>
#include "rederrno.h"
#include "redosserv.h"
#include "MET.h"

REDSTATUS
RedOsClockInit(void)
{
    return 0;
}

REDSTATUS
RedOsClockUninit(void)
{
    return 0;
}

/* Get the time for the Reliance-Edge filesystem. */
uint32_t
RedOsClockGetTime(void)
{
    return getUnixTime();
}

