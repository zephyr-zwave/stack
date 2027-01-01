// Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
// SPDX-License-Identifier: Apache-2.0
//
// zwave-js as the host: start, add a light, switch it, remove it, with S2 and then with S0. With
// long_range at the end, by SmartStart in Long Range instead; the light sleeps with sleeping.
// With dual, the controller runs both networks and the light joins the classic one with S2.
// With sensor or long_range sensor, device 1 is a sleeping door sensor instead of the light.
// Usage: node zwave_js.mjs <sim_pace> <simulation id> <device number> <controller's output>
//        [long_range [sleeping | sensor] | dual | sensor]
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
/** Time until a light that sleeps does, in ms. */
const ASLEEP_MS = 15_000;
/** The beam that wakes it takes longer than this, in ms. */
const BEAM_MS = 1000;
/** Turns of the event loop without work that make zwave-js idle. */
const IDLE_TURNS = 5;
/** Pending work, among the names of process.getActiveResourcesInfo(). */
const WORK = /Req|Request|Job/;

const realTimeout = globalThis.setTimeout;
const turn = () => new Promise((r) => setImmediate(r));
const [pacePath, simId, dev, logFile, ...options] = process.argv.slice(2);
const network = options.find((o) => o === "long_range" || o === "dual");
const sleeping = options.includes("sleeping");
const sensor = options.includes("sensor");

/** What a device prints when it starts. */
async function printed(file, what) {
	for (let i = 0; i < 600; i++) {
		const m = what.exec(readFileSync(file, "utf8"));

		if (m) {
			return m[1];
		}
		await new Promise((r) => realTimeout(r, 100));
	}
	throw new Error(`${file} has no ${what}`);
}

const pace = spawn(pacePath, [simId, dev], { stdio: ["pipe", "pipe", "inherit"] });
const answers = createInterface({ input: pace.stdout })[Symbol.asyncIterator]();
const path = await printed(logFile, /uart1 connected to pseudotty: (\S+)/);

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
	const { parseQRCodeString, Protocols, SecurityClass } = await import("@zwave-js/core");
	const { Driver, InclusionStrategy, InclusionState, RFRegion } = await import("zwave-js");
	const key = (n) => Buffer.alloc(16, n);
	const driver = new Driver(path, {
		storage: { cacheDir },
		logConfig: { enabled: "ZWAVE_JS_LOG" in process.env, level: "debug", forceConsole: true },
		securityKeys: { S2_Unauthenticated: key(1), S2_Authenticated: key(2),
				S2_AccessControl: key(3), S0_Legacy: key(4) },
		securityKeysLongRange: { S2_Authenticated: key(5), S2_AccessControl: key(6) },
		rf: network ? { region: RFRegion["Europe (Long Range)"] } : undefined,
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

	/** Interview the light, switch it and remove it. */
	async function use(node, securityClass) {
		await event(node, "interview completed");
		log("interviewed");
		assert.equal(node.getHighestSecurityClass(), securityClass);

		if (sensor) {
			await watch(node);
			await remove(node);
			return;
		}

		const light = node.commandClasses["Binary Switch"];

		if (sleeping) {
			assert.equal(node.isFrequentListening, "1000ms");
			await new Promise((r) => setTimeout(r, ASLEEP_MS));

			const asleep = Date.now();

			await light.set(true);
			assert(Date.now() - asleep > BEAM_MS, "it was awake");
		}

		for (const on of [true, false]) {
			await light.set(on);
			assert.equal((await light.get()).currentValue, on);
			log("switched", on ? "on" : "off");
		}
		await remove(node);
	}

	/** Take the door's reports, and set the sensor to wake up every minute. */
	async function watch(node) {
		const wakeUp = node.commandClasses["Wake Up"];
		/* Access Control, Door state: closed 0x17, open 0x16. */
		const door = () => new Promise((r) => {
			const listen = (_, args) => {
				if (args.commandClassName === "Notification" &&
				    args.propertyKey === "Door state") {
					node.off("value updated", listen);
					node.off("value added", listen);
					r(args.newValue);
				}
			};

			node.on("value updated", listen);
			node.on("value added", listen);
		});

		assert(node.canSleep);
		assert.equal(node.getValue({ commandClass: 0x84, property: "controllerNodeId" }), 1);
		for (let i = 0, last; i < 3; i++) {
			const value = await door();

			log("door", value);
			assert([0x16, 0x17].includes(value) && value !== last);
			last = value;
		}

		/* Held until it wakes. */
		await wakeUp.setInterval(60, 1);

		const woken = event(node, "wake up");

		await woken;
		assert.equal((await wakeUp.getInterval()).wakeUpInterval, 60);
		log("interval set");
	}

	async function remove(node) {
		const removed = event(controller, "node removed");

		assert(await controller.beginExclusion());
		assert.equal((await removed)[0].id, node.id);
		log("removed", node.id);
		assert.deepEqual([...controller.nodes.keys()], [1]);
	}

	/** Add the light by its QR code, in Long Range. */
	async function longRange() {
		const qr = await parseQRCodeString(await printed(process.env.LIGHT_LOG, /QR code (\d+)/));
		const added = event(controller, "node added");

		assert(controller.supportsLongRange);
		assert(qr.supportedProtocols.includes(Protocols.ZWaveLongRange));
		controller.provisionSmartStartNode({ ...qr, protocol: Protocols.ZWaveLongRange,
						     securityClasses: qr.requestedSecurityClasses });

		const [node, result] = await added;

		log("added", node.id, JSON.stringify(result));
		assert(!result.lowSecurity);
		assert.equal(node.id, 256);
		assert.equal(node.protocol, Protocols.ZWaveLongRange);
		/* It waits for others that may come. */
		assert.equal(controller.inclusionState, InclusionState.SmartStart);
		await use(node, SecurityClass.S2_Authenticated);
	}

	/** Add the light, which is in learn mode. */
	async function round(strategy, securityClass) {
		const added = event(controller, "node added");

		assert(await controller.beginInclusion({
			strategy,
			userCallbacks: {
				/* It needs no PIN. */
				grantSecurityClasses: async (req) => ({
					...req, securityClasses: [SecurityClass.S2_Unauthenticated],
				}),
				validateDSKAndEnterPIN: async () => false,
				abort: () => log("S2 bootstrapping aborted"),
			},
		}));

		const [node, result] = await added;

		log("added", node.id, JSON.stringify(result));
		assert(!result.lowSecurity);
		assert.equal(node.protocol, Protocols.ZWave);
		assert.equal(controller.inclusionState, InclusionState.Idle);
		await use(node, securityClass);
	}

	if (network === "long_range") {
		await longRange();
	} else if (network === "dual") {
		/* One HomeID for both (5008 clause 3.18). */
		assert(controller.supportsLongRange);
		await round(InclusionStrategy.Security_S2, SecurityClass.S2_Unauthenticated);
	} else {
		await round(InclusionStrategy.Security_S2, SecurityClass.S2_Unauthenticated);
		if (!sensor) {
			await round(InclusionStrategy.Security_S0, SecurityClass.S0_Legacy);
		}
	}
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
