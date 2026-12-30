#ifndef SYNORING_TOUCH_TX_H_
#define SYNORING_TOUCH_TX_H_

#include <stdbool.h>
#include <stdint.h>

/* Hand an encoded TouchFrame to the radio without ever blocking the caller.
 * At most TOUCH_TX_IN_FLIGHT frames sit in the Bluetooth stack; frames that
 * arrive meanwhile replace each other (see touch_mailbox.h). `release` marks
 * the frame that ends a contact: it is always delivered while connected. */
void touch_tx_submit(const uint8_t *data, uint16_t len, bool release);
/* Connection closed: forget queued frames and frames the stack dropped. */
void touch_tx_disconnected(void);

#endif /* SYNORING_TOUCH_TX_H_ */
