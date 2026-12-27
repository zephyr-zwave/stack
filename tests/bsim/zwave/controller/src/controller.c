/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief The controller and the light, each a full stack on a radio of its own.
 *
 * Device 0 is the controller and the test. Device 1 is the light: nothing but the air connects
 * the two, so the light enters learn mode at set times, which the test waits for.
 */

#include <string.h>
#include <bsim_args_runner.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/zwave/app.h>
#include <zephyr/zwave/controller.h>
#include "zwave_test.h"

/** Device number of the controller. */
#define DEV_CONTROLLER            0
/** Time between two steps: enough for one, with neighbour discovery. */
#define STEP_S                    20
/** Time in a step after which its frames are over. */
#define STEP_MARGIN_S             5
/** Time for a command to take effect. */
#define SETTLE                    K_MSEC(300)
/** NodeIDs the light gets in the first network: they are not reused. */
#define FIRST_ID                  2
#define SECOND_ID                 3
/** Generic Device Class: Static Controller (5046 clause 7.3.5). */
#define GENERIC_STATIC_CONTROLLER 0x02
/** Generic Device Class: Binary Switch. */
#define GENERIC_SWITCH_BINARY     0x10
/** Binary Switch Command Class, and its commands. */
#define CC_SWITCH_BINARY          0x25
#define SWITCH_BINARY_SET         0x01
#define SWITCH_BINARY_GET         0x02
#define SWITCH_BINARY_REPORT      0x03

/** What the light does, one step every @ref STEP_S. */
enum light_step {
	/** Out of the way while the controller forms its network. */
	LIGHT_START,
	/** Learn mode, to be added. */
	LIGHT_ADDED,
	/** Learn mode, to be removed. */
	LIGHT_REMOVED,
	/** Learn mode, to be added again. */
	LIGHT_ADDED_AGAIN,
	/** Learn mode, to be removed by the controller of another network. */
	LIGHT_REMOVED_FOREIGN,
	/** Learn mode, to be added to that network. */
	LIGHT_ADDED_FOREIGN,
	/** Radio off. */
	LIGHT_DEAD,
};

static const struct device *const radio = DEVICE_DT_GET(DT_CHOSEN(zephyr_zwave_radio));

/** Sleep until a step begins. */
static void wait_step(enum light_step step)
{
	k_sleep(K_TIMEOUT_ABS_MS(step * STEP_S * MSEC_PER_SEC));
}

static void light_switch(bool on)
{
	printk("light %s\n", on ? "on" : "off");
}

/** Be the light. */
static void light_run(void)
{
	static const struct zwave_app_info info = {
		.generic = GENERIC_SWITCH_BINARY,
		.role_type = ZWAVE_PLUS_ROLE_END_NODE_ALWAYS_ON,
	};
	static const struct zwave_app_cb cb = {.switch_set = light_switch};

	__ASSERT_NO_MSG(zwave_app_init(radio, &info, &cb) == 0);
	__ASSERT_NO_MSG(settings_load() == 0);
	__ASSERT_NO_MSG(zwave_app_resume() == 0);

	for (enum light_step step = LIGHT_ADDED; step < LIGHT_DEAD; step++) {
		wait_step(step);
		__ASSERT_NO_MSG(zwave_app_learn_mode(true) == 0);
	}
	wait_step(LIGHT_DEAD);
	__ASSERT_NO_MSG(zwave_radio_stop(radio) == 0);
	k_sleep(K_FOREVER);
}

/** What the controller advertises. */
static const struct zwave_nwk_node_info ctl_info = {
	.basic = ZWAVE_NWK_BASIC_STATIC_CONTROLLER,
	.generic = GENERIC_STATIC_CONTROLLER,
};

static struct zwave_nwk nwk;
static struct zwave_ctl ctl;

/** Last controller event and its NodeID. */
static enum zwave_ctl_event last_event;
static uint8_t last_event_id;
/** Given at every event but @ref ZWAVE_CTL_EVT_NODE_FOUND. */
static K_SEM_DEFINE(event_sem, 0, K_SEM_MAX_LIMIT);
/** NodeID and Command Classes of the last Node Information Frame. */
static uint8_t nif_id;
static bool nif_switch;
/** Value of the last Binary Switch Report, or -1. */
static int report;

static void ctl_event(struct zwave_ctl *c, enum zwave_ctl_event event, uint16_t node_id)
{
	ARG_UNUSED(c);

	if (event == ZWAVE_CTL_EVT_NODE_FOUND) {
		return;
	}
	last_event = event;
	last_event_id = node_id;
	k_sem_give(&event_sem);
}

static void ctl_node_info(struct zwave_ctl *c, uint16_t node_id, const struct zwave_ctl_nif *nif)
{
	ARG_UNUSED(c);

	nif_id = node_id;
	nif_switch = memchr(nif->cmd_classes, CC_SWITCH_BINARY, nif->cmd_classes_len) != NULL;
}

static void nwk_rx(struct zwave_nwk *n, const struct zwave_nwk_rx *rx)
{
	ARG_UNUSED(n);

	if (rx->len >= 3 && rx->data[0] == CC_SWITCH_BINARY &&
	    rx->data[1] == SWITCH_BINARY_REPORT) {
		report = rx->data[2];
	}
}

static void nwk_event(struct zwave_nwk *n, enum zwave_nwk_event event)
{
	ARG_UNUSED(n);
	ARG_UNUSED(event);
}

static const struct zwave_nwk_cb nwk_cb = {.rx = nwk_rx, .event = nwk_event};
static const struct zwave_ctl_cb ctl_cb = {.event = ctl_event, .node_info = ctl_node_info};

/** Start the controller as after a reset, from what is stored. */
static void restart(void)
{
	(void)zwave_radio_stop(radio);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(zwave_ctl_init(&ctl, &nwk, radio, &ctl_info, &nwk_cb, &ctl_cb) == 0);
	TEST_ASSERT_NO_MSG(zwave_ctl_start(&ctl) == 0);
}

/** Expect one event before the light's next step, and none after it. */
static void expect(enum light_step step, enum zwave_ctl_event event, uint8_t node_id)
{
	wait_step(step);
	k_sleep(K_SECONDS(STEP_S - STEP_MARGIN_S));
	TEST_ASSERT(k_sem_take(&event_sem, K_NO_WAIT) == 0, "no event in step %d", step);
	TEST_ASSERT(k_sem_count_get(&event_sem) == 0, "more than one event");
	TEST_ASSERT(last_event == event, "event %d", last_event);
	TEST_ASSERT(last_event_id == node_id, "NodeID %u", last_event_id);
}

/** Switch the light and read it back. */
static void check_switch(uint8_t id, uint8_t value)
{
	const uint8_t set[] = {CC_SWITCH_BINARY, SWITCH_BINARY_SET, value};
	const uint8_t get[] = {CC_SWITCH_BINARY, SWITCH_BINARY_GET};

	report = -1;
	TEST_ASSERT_NO_MSG(zwave_nwk_send(&nwk, id, set, sizeof(set)) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(zwave_nwk_send(&nwk, id, get, sizeof(get)) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT(report == value, "report %d", report);
}

/** The life of a network with one light in it (5006 clauses 4.5.3 to 4.5.6). */
static void test_light(void)
{
	TEST_START("light");

	const uint8_t request_nif[] = {0x01, 0x02};
	struct zwave_ctl_node node;
	uint32_t home_id;

	/* A new network, with the controller alone in it. */
	restart();
	home_id = zwave_nwk_home_id(&nwk);
	TEST_ASSERT(home_id >= 0xC0000000, "HomeID %08x", home_id);
	TEST_ASSERT_NO_MSG(zwave_nwk_node_id(&nwk) == ZWAVE_CTL_NODE_ID);
	TEST_ASSERT_NO_MSG(zwave_ctl_node(&ctl, ZWAVE_CTL_NODE_ID, &node) == 0);
	TEST_ASSERT_NO_MSG(node.basic == ZWAVE_NWK_BASIC_STATIC_CONTROLLER);
	TEST_ASSERT_NO_MSG(zwave_ctl_node(&ctl, FIRST_ID, NULL) == -ENOENT);

	/* Neither mode takes a node that does not ask; one can be left and changed. */
	TEST_ASSERT_NO_MSG(zwave_ctl_remove_node(&ctl, ZWAVE_CTL_DIRECT) == 0);
	TEST_ASSERT_NO_MSG(zwave_ctl_remove_node(&ctl, ZWAVE_CTL_OFF) == 0);
	TEST_ASSERT_NO_MSG(zwave_ctl_add_node(&ctl, ZWAVE_CTL_DIRECT) == 0);
	expect(LIGHT_ADDED, ZWAVE_CTL_EVT_NODE_ADDED, FIRST_ID);
	TEST_ASSERT_NO_MSG(nif_id == FIRST_ID);
	TEST_ASSERT(nif_switch, "no Binary Switch in the NIF");
	TEST_ASSERT_NO_MSG(zwave_ctl_node(&ctl, FIRST_ID, &node) == 0);
	TEST_ASSERT_NO_MSG(node.basic == ZWAVE_NWK_BASIC_END_NODE);
	TEST_ASSERT_NO_MSG(node.generic == GENERIC_SWITCH_BINARY);
	TEST_ASSERT_NO_MSG(zwave_ctl_node_listening(&node));
	TEST_ASSERT(node.neighbours[0] == BIT(ZWAVE_CTL_NODE_ID - 1), "neighbours %02x",
		    node.neighbours[0]);
	check_switch(FIRST_ID, 0xFF);

	/* The network outlives a reset. */
	restart();
	TEST_ASSERT_NO_MSG(zwave_nwk_home_id(&nwk) == home_id);
	TEST_ASSERT_NO_MSG(zwave_ctl_node(&ctl, FIRST_ID, &node) == 0);
	TEST_ASSERT_NO_MSG(node.generic == GENERIC_SWITCH_BINARY);
	TEST_ASSERT_NO_MSG(node.neighbours[0] == BIT(ZWAVE_CTL_NODE_ID - 1));
	check_switch(FIRST_ID, 0x00);

	/* A listed node's NIF goes to the application. */
	nif_id = 0;
	TEST_ASSERT_NO_MSG(zwave_nwk_send(&nwk, FIRST_ID, request_nif, sizeof(request_nif)) == 0);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(nif_id == FIRST_ID);

	TEST_ASSERT_NO_MSG(zwave_ctl_remove_node(&ctl, ZWAVE_CTL_DIRECT) == 0);
	expect(LIGHT_REMOVED, ZWAVE_CTL_EVT_NODE_REMOVED, FIRST_ID);
	TEST_ASSERT_NO_MSG(zwave_ctl_node(&ctl, FIRST_ID, NULL) == -ENOENT);
	restart();
	TEST_ASSERT(zwave_ctl_node(&ctl, FIRST_ID, NULL) == -ENOENT, "still stored");

	/* The next one gets another NodeID. */
	TEST_ASSERT_NO_MSG(zwave_ctl_add_node(&ctl, ZWAVE_CTL_DIRECT) == 0);
	expect(LIGHT_ADDED_AGAIN, ZWAVE_CTL_EVT_NODE_ADDED, SECOND_ID);
	check_switch(SECOND_ID, 0xFF);

	/* A controller reset to defaults forms another network and frees the light of its own. */
	TEST_ASSERT_NO_MSG(zwave_ctl_reset(&ctl) == 0);
	TEST_ASSERT_NO_MSG(zwave_nwk_home_id(&nwk) != home_id);
	home_id = zwave_nwk_home_id(&nwk);
	restart();
	TEST_ASSERT_NO_MSG(zwave_nwk_home_id(&nwk) == home_id);
	TEST_ASSERT(zwave_ctl_node(&ctl, SECOND_ID, NULL) == -ENOENT, "still stored");
	TEST_ASSERT_NO_MSG(zwave_ctl_remove_node(&ctl, ZWAVE_CTL_DIRECT) == 0);
	expect(LIGHT_REMOVED_FOREIGN, ZWAVE_CTL_EVT_NODE_REMOVED, 0);

	TEST_ASSERT_NO_MSG(zwave_ctl_add_node(&ctl, ZWAVE_CTL_DIRECT) == 0);
	expect(LIGHT_ADDED_FOREIGN, ZWAVE_CTL_EVT_NODE_ADDED, FIRST_ID);

	/* Only a node that does not answer can be dropped. */
	TEST_ASSERT_NO_MSG(zwave_ctl_remove_failed(&ctl, FIRST_ID) == -EADDRINUSE);
	TEST_ASSERT_NO_MSG(zwave_ctl_remove_failed(&ctl, SECOND_ID) == -ENOENT);
	TEST_ASSERT_NO_MSG(zwave_ctl_remove_failed(&ctl, ZWAVE_CTL_NODE_ID) == -ENOENT);
	wait_step(LIGHT_DEAD);
	k_sleep(SETTLE);
	TEST_ASSERT_NO_MSG(zwave_ctl_remove_failed(&ctl, FIRST_ID) == 0);
	TEST_ASSERT_NO_MSG(zwave_ctl_node(&ctl, FIRST_ID, NULL) == -ENOENT);

	/* A stored network that cannot be read is not replaced. */
	TEST_ASSERT_NO_MSG(settings_save_one("zwave_ctl/n/7", "x", 1) == 0);
	(void)zwave_radio_stop(radio);
	TEST_ASSERT_NO_MSG(zwave_ctl_init(&ctl, &nwk, radio, &ctl_info, &nwk_cb, &ctl_cb) == 0);
	TEST_ASSERT_NO_MSG(zwave_ctl_start(&ctl) == -EIO);

	ZWAVE_TEST_PASS_AND_EXIT("light");
}

/** Be the light until the simulation ends, which is no failure of this device. */
static void node_main(void)
{
	TEST_PASS("node");
	light_run();
}

static const struct bst_test_instance controller_tests[] = {
	{.test_id = "light", .test_main_f = test_light},
	{.test_id = "node", .test_main_f = node_main},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_controller_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, controller_tests);
}

bst_test_install_t test_installers[] = {
	test_controller_install,
	NULL,
};

int main(void)
{
	bst_main();

	return 0;
}
