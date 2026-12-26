// SPDX-License-Identifier: Apache-2.0
//
// zwave-js as the host: start, add a light, switch it, remove it, with S2 and then with S0.
// Usage: node zwave_js.mjs <sim_pace> <simulation id> <device number> <controller's output>
//
// zwave-js sees simulated time: its clock and timers are replaced, and each simulated
// millisecond passes only once it has nothing left to do. Set ZWAVE_JS_LOG for its log.

import assert from "node:assert/strict";
import { spawn } from "node:child_process";
import { readFileSync } from "node:fs";
import { mkdtemp, rm } from "node:fs/promises";
import { tmpdir } from "node:os";
import { createInterface } from "node:readline";
import FakeTimers from "@sinonjs/fake-timers";

/** Simulated time for all of it, in ms. */
const TIME_LIMIT_MS = 600_000;
/** Turns of the event loop without work that make zwave-js idle. */
const IDLE_TURNS = 5;
/** Pending work, among the names of process.getActiveResourcesInfo(). */
const WORK = /Req|Request|Job/;

const realTimeout = globalThis.setTimeout;
const turn = () => new Promise((r) => setImmediate(r));
const [pacePath, simId, dev, logFile] = process.argv.slice(2);

/** The name of the controller's port, which it prints when it starts. */
async function port() {
	for (let i = 0; i < 600; i++) {
		const m = /uart1 connected to pseudotty: (\S+)/.exec(readFileSync(logFile, "utf8"));

		if (m) {
			return m[1];
		}
		await new Promise((r) => realTimeout(r, 100));
	}
	throw new Error("the controller did not start");
}

const pace = spawn(pacePath, [simId, dev], { stdio: ["pipe", "pipe", "inherit"] });
const answers = createInterface({ input: pace.stdout })[Symbol.asyncIterator]();
const path = await port();

assert.equal((await answers.next()).value, "ok");

const clock = FakeTimers.install({
	now: Date.now(),
	toFake: ["Date", "setTimeout", "clearTimeout", "setInterval", "clearInterval",
		 "performance", "hrtime"],
});
const began = Date.now();
const log = (...a) => console.log(`host: ${(Date.now() - began) / 1000} s:`, ...a);

/** Let simulated time pass, until told to stop. */
async function run(state) {
	while (!state.done) {
		for (let idle = 0; idle < IDLE_TURNS; idle++) {
			await turn();
			if (process.getActiveResourcesInfo().some((r) => WORK.test(r))) {
				idle = 0;
			}
		}
		assert(Date.now() - began < TIME_LIMIT_MS, "it takes too long");
		pace.stdin.write("1\n");
		assert.equal((await answers.next()).value, "ok", "the simulation ended");
		clock.tick(1);
	}
}

/** What this checks. */
async function scenario(cacheDir) {
	/* Only now: they must find the simulated clock. */
	const { SecurityClass } = await import("@zwave-js/core");
	const { Driver, InclusionStrategy, InclusionState } = await import("zwave-js");
	const key = (n) => Buffer.alloc(16, n);
	const driver = new Driver(path, {
		storage: { cacheDir },
		logConfig: { enabled: "ZWAVE_JS_LOG" in process.env, level: "debug", forceConsole: true },
		securityKeys: { S2_Unauthenticated: key(1), S2_Authenticated: key(2),
				S2_AccessControl: key(3), S0_Legacy: key(4) },
	});
	const event = (from, name) => new Promise((r) => from.once(name, (...a) => r(a)));
	const ready = event(driver, "driver ready");

	driver.on("error", (e) => log("error:", e.message));
	await driver.start();
	await ready;

	const { controller } = driver;

	log("ready, home", controller.homeId.toString(16));
	assert.deepEqual([...controller.nodes.keys()], [1]);
	/* Set Tx Status Report: it takes the list of these commands as 5023 has it. */
	assert(controller.isSerialAPISetupCommandSupported(0x02));

	/** Add the light, switch it and remove it. */
	async function round(strategy, securityClass) {
		/* Refusing the PIN is enough: the light asks for S2 Unauthenticated only. */
		const added = event(controller, "node added");

		assert(await controller.beginInclusion({
			strategy,
			userCallbacks: {
				grantSecurityClasses: async (req) => req,
				validateDSKAndEnterPIN: async () => false,
				abort: () => log("S2 bootstrapping aborted"),
			},
		}));

		const [node, result] = await added;

		log("added", node.id, JSON.stringify(result));
		assert(!result.lowSecurity);
		await event(node, "interview completed");
		log("interviewed");
		assert.equal(node.getHighestSecurityClass(), securityClass);

		const light = node.commandClasses["Binary Switch"];

		for (const on of [true, false]) {
			await light.set(on);
			assert.equal((await light.get()).currentValue, on);
			log("switched", on ? "on" : "off");
		}

		const removed = event(controller, "node removed");

		assert.equal(controller.inclusionState, InclusionState.Idle);
		assert(await controller.beginExclusion());
		assert.equal((await removed)[0].id, node.id);
		log("removed", node.id);
		assert.deepEqual([...controller.nodes.keys()], [1]);
	}

	await round(InclusionStrategy.Security_S2, SecurityClass.S2_Unauthenticated);
	await round(InclusionStrategy.Security_S0, SecurityClass.S0_Legacy);
	await driver.destroy();
}

const cacheDir = await mkdtemp(`${tmpdir()}/zwave-js-`);
const state = { done: false };

try {
	await Promise.race([
		scenario(cacheDir).finally(() => { state.done = true; }),
		run(state).then(() => new Promise(() => {})),
	]);
	console.log("PASSED");
} catch (e) {
	console.error("FAILED", e);
	process.exitCode = 1;
}
await rm(cacheDir, { recursive: true });
pace.stdin.end();
await new Promise((r) => pace.once("close", r));
process.exit();
