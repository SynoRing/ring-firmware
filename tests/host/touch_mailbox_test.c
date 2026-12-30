/* Host test for the touch frame mailbox (src/touch_mailbox.c). */
#include "touch_mailbox.h"
#include <assert.h>
#include <stdio.h>

static struct touch_mailbox box;

static void put(uint8_t id, bool release)
{
	assert(touch_mailbox_put(&box, &id, 1, release));
}

static void expect(uint8_t id, bool release)
{
	struct touch_mail m;
	assert(touch_mailbox_take(&box, &m));
	assert(m.len == 1 && m.data[0] == id && m.release == release);
}

static void expect_empty(void)
{
	struct touch_mail m;
	assert(!touch_mailbox_take(&box, &m) && box.count == 0);
}

int main(void)
{
	uint8_t big[TOUCH_MAIL_SIZE + 1] = {0};

	/* A link that keeps up: every frame goes out in order. */
	put(1, false); expect(1, false);
	put(2, false); expect(2, false);
	expect_empty();
	assert(box.replaced == 0);

	/* A stalled link: only the newest position survives. */
	put(1, false); put(2, false); put(3, false);
	assert(box.count == 1 && box.replaced == 2);
	expect(3, false); expect_empty();

	/* The release replaces the stale position but is itself kept. */
	put(1, false); put(2, true);
	assert(box.count == 1);
	put(3, false); put(4, false);          /* next contact starts behind it */
	assert(box.count == 2);
	expect(2, true); expect(4, false); expect_empty();

	/* A whole tap during a stall: its release is delivered. */
	put(1, true);                           /* end of the previous contact */
	put(2, false); put(3, true);            /* tap: down, up */
	put(4, false);                          /* finger down again */
	assert(box.count == 3);
	expect(1, true); expect(3, true); expect(4, false); expect_empty();

	/* Raw idle frames (no contact, not a release) coalesce like positions. */
	put(1, false); put(2, false);
	expect(2, false); expect_empty();

	/* Full: the newest frame takes the tail, older contacts stay. */
	touch_mailbox_clear(&box); box.replaced = 0;
	put(1, true); put(2, true); put(3, true); put(4, true);
	assert(box.count == TOUCH_MAIL_COUNT);
	put(5, true); put(6, false);
	assert(box.count == TOUCH_MAIL_COUNT && box.replaced == 2);
	expect(1, true); expect(2, true); expect(3, true); expect(6, false); expect_empty();

	/* Oversized frames are refused and leave the box alone. */
	put(7, false);
	assert(!touch_mailbox_put(&box, big, sizeof(big), false));
	assert(touch_mailbox_put(&box, big, TOUCH_MAIL_SIZE, true));
	touch_mailbox_clear(&box); expect_empty();

	puts("PASS: touch mailbox");
	return 0;
}
