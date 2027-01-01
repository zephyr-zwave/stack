/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Lets a program outside the simulation, such as a Serial API host, set its pace.
 *
 * A BabbleSim device without a radio. The simulation waits while this device does not ask for
 * more time, and it asks for as many milliseconds as a line on stdin says, answering "ok" once
 * they have passed. At the end of stdin the simulation ends.
 *
 * Usage: sim_pace <simulation id> <device number>
 */

#include <stdio.h>
#include <stdlib.h>
#include <bs_pc_base.h>

/** The PHY's name in the simulation. */
#define PHY_ID    "SubG"
/** First wait, in us: lets every device start. */
#define START_US  1
/** Microseconds in a millisecond. */
#define US_PER_MS 1000

int main(int argc, char **argv)
{
	pb_dev_state_t dev = {0};
	pb_wait_t wait = {.end = START_US};
	char line[32];

	if (argc != 3) {
		fprintf(stderr, "usage: %s <simulation id> <device number>\n", argv[0]);
		return 2;
	}
	if (pb_dev_init_com(&dev, atoi(argv[2]), argv[1], PHY_ID) != 0) {
		return 1;
	}
	while (pb_dev_request_wait_block(&dev, &wait) != -1) {
		puts("ok");
		fflush(stdout);
		if (fgets(line, sizeof(line), stdin) == NULL) {
			pb_dev_terminate(&dev);
			return 0;
		}
		wait.end += strtoul(line, NULL, 10) * US_PER_MS;
	}
	/* Another device or the PHY ended the simulation. */
	pb_dev_disconnect(&dev);

	return 1;
}
