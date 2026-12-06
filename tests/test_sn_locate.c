/* Host test for the root's locator: weak windows and LOST. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "sn_locate.h"

static const uint8_t MAC[6] = {1, 2, 3, 4, 5, 6};
static int lost, found;

static void on_loc(enum sn_loc_change what, const struct sn_loc *loc, uint8_t prev)
{
	(void)loc;
	(void)prev;
	lost += what == SN_LOC_LOST;
	found += what == SN_LOC_FOUND;
}

static void sight(uint8_t w, uint8_t n, int64_t t)
{
	sn_sighting_t s = {.wearable_id = w, .rssi_avg = -60, .rssi_max = -55, .n_heard = n};

	sn_loc_sighting(1, MAC, &s, t);
	sn_loc_tick(t);
}

int main(void)
{
	const int64_t S = 1000000;
	int64_t t = 0;

	sn_loc_init(on_loc, NULL);
	for (int i = 0; i < 5; i++) {
		sight(91, 5, t += S);
	}
	assert(found == 1 && lost == 0);

	/* One window with a single advert: not a location, but not LOST either. */
	sight(91, 1, t += S);
	sight(91, 5, t += S);
	assert(lost == 0 && found == 1);

	/* Two weak windows in a row still fit in the 3 s expiry. */
	sight(91, 1, t += S);
	sight(91, 1, t += S);
	sight(91, 5, t += S);
	assert(lost == 0);

	/* Only weak windows for longer than the expiry: LOST, then FOUND. */
	for (int i = 0; i < 4; i++) {
		sight(91, 1, t += S);
	}
	assert(lost == 1);
	sight(91, 5, t += S);
	assert(found == 2);

	/* Silence: LOST after the expiry. */
	sight(92, 5, t += S);
	sn_loc_tick(t + S / 2);
	assert(lost == 1);
	sn_loc_tick(t + 4 * S);
	assert(lost == 3); /* 91 and 92 */
	printf("sn_locate: ok\n");
	return 0;
}
