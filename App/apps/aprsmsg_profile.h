#ifndef APPS_APRSMSG_PROFILE_H
#define APPS_APRSMSG_PROFILE_H

/* Mutable APRS MSG profile asset block.  APRS CFG owns the UI; APRS MSG only
 * consumes this fixed layout when it builds a frame.  Bump the magic whenever
 * a field gains values an older APRS MSG would reject: the configuration
 * proxy then finds no target and APRS CFG shows a mismatch instead of
 * saving.  The block must stay within APP_CONFIG_PROXY_MAX (117 bytes).
 *
 * The next message number lives here so it can be shown and set in MSG
 * Edit, but APRS MSG cannot write its own assets, so the number it
 * actually uses is kept in its local config and advanced after every
 * send.  APRS CFG's SEND hands the number to use to APRS MSG in the
 * hand-off message and stores the following number back here, so the two
 * stay in step through the normal configure-then-send flow. */
#define APRSMSG_PROFILE_MAGIC   0x31474D41u /* "AMG1" */
#define APRSMSG_PROFILE_LEN     91u
#define APRSMSG_MSG_MAX         67u
#define APRSMSG_CALL_MAX        6u
#define APRSMSG_PATH_MAX        3u  /* 0 DIRECT, 1 WIDE1-1, 2 WIDE1-1,WIDE2-1, 3 ARISS */

#define APRSMSG_PROFILE_MSG_LEN   4u
#define APRSMSG_PROFILE_ROUTE     5u  /* path in bits 5:4, own SSID in bits 3:0   */
#define APRSMSG_PROFILE_DROUTE    6u  /* twist + 4 in bits 7:4, dest SSID in 3:0  */
#define APRSMSG_PROFILE_LEVEL     7u  /* tone gain 10-127                         */
#define APRSMSG_PROFILE_MSGNUM    8u  /* next message number 1-99, as set in Edit */
#define APRSMSG_PROFILE_RESERVED  9u  /* reserved, 0                              */
#define APRSMSG_PROFILE_OWN_LEN   10u
#define APRSMSG_PROFILE_OWN       11u /* 6 bytes, space-padded                    */
#define APRSMSG_PROFILE_DST_LEN   17u
#define APRSMSG_PROFILE_DST       18u /* 6 bytes, space-padded                    */
#define APRSMSG_PROFILE_MSG       24u /* 67 bytes, space-padded                   */

_Static_assert(APRSMSG_PROFILE_MSG + APRSMSG_MSG_MAX == APRSMSG_PROFILE_LEN,
               "APRS MSG profile layout must match its declared length");

/* Overlay hand-off protocol between the pair.  The profile itself stays in
 * the configuration proxy, not in the mailbox; the mailbox carries one
 * request byte, plus an optional settings seed (see below).
 *
 * APRS MSG -> APRS CFG: MSG_HANDOFF_EDIT (edit, then return).  The
 *   v0.1/v0.2 local-config settings are not migrated; they are entered
 *   once in APRS CFG, which pre-fills the own callsign from the boot
 *   message while the profile's own callsign is empty.
 * APRS CFG -> APRS MSG: MSG_HANDOFF_SEND followed by the message number
 *   to use (transmit the profile message once, then listen), or
 *   MSG_HANDOFF_RETURN (back, no transmission). */
#define APRSMSG_APP_NAME        "APRS MSG"
#define APRSMSG_CFG_APP_NAME    "APRS CFG"
#define MSG_HANDOFF_EDIT        'E'
#define MSG_HANDOFF_SEND        'S'
#define MSG_HANDOFF_RETURN      'R'

#endif
