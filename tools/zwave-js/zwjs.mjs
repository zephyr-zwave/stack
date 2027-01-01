// Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
// SPDX-License-Identifier: Apache-2.0
//
// Drive a Silicon Labs Serial API controller with zwave-js to include or exclude a node.
// Usage: node zwjs.mjs <serial port> <mode> [seconds] [PIN|QR|nodes|node,file]
//   include     classic inclusion, no security
//   include-s2  grants the S2 classes the node asks for; S2 Authenticated and Access
//               Control only with the PIN (the first 5 digits of the DSK)
//   include-s0  classic inclusion with Security 0 only
//   smartstart  provisions the node from its QR code string and waits for it to join; the
//               entry is removed again on exit
//   multicast   switches a group of nodes, e.g. 10,9, on and off (S2 Multicast if secure)
//   sleepy      switches a node, e.g. 12, on and off, or locks and unlocks it, idle before each so that a FLiRS node
//               sleeps and needs a beam
//   remove-failed  removes nodes that no longer answer, e.g. 3,4, from the controller
//   update      interviews a node again and sends it a signed image, e.g. 11,zephyr.signed.bin
//   exclude, listen
// Network keys are made once in cache/. Needs `npm install zwave-js` in this folder. The
// debug log goes to zwave-<date>.log here.

import { randomBytes } from "node:crypto";
import { existsSync, mkdirSync, readFileSync, writeFileSync } from "node:fs";
import { parseQRCodeString, SecurityClass } from "@zwave-js/core";
import { DoorLockMode, Driver, InclusionStrategy, RFRegion } from "zwave-js";

const [port, mode, seconds = "120", pin] = process.argv.slice(2);
const modes = ["include", "include-s2", "include-s0", "smartstart", "multicast", "sleepy",
	       "remove-failed", "update", "exclude", "listen"];
if (!port || !modes.includes(mode)) {
	console.error(`usage: node zwjs.mjs <port> ${modes.join("|")} [seconds] ` +
		      "[PIN|QR|node,node|node,file]");
	process.exit(2);
}
const here = (f) => new URL(f, import.meta.url).pathname;
/** The controller's network keys, made once. */
function networkKeys() {
	const f = here("./cache/keys.json");

	if (!existsSync(f)) {
		mkdirSync(here("./cache"), { recursive: true });
		const k = {};
		for (const n of ["S2_Unauthenticated", "S2_Authenticated", "S2_AccessControl",
				 "S0_Legacy"]) {
			k[n] = randomBytes(16).toString("hex");
		}
		writeFileSync(f, JSON.stringify(k));
	}
	const k = JSON.parse(readFileSync(f, "utf8"));

	return Object.fromEntries(Object.entries(k).map(([n, v]) => [n, Buffer.from(v, "hex")]));
}
/** Longer than a FLiRS node stays awake. */
const SLEEPY_IDLE_MS = 6000;
const t0 = Date.now();
const log = (...a) => console.log(((Date.now() - t0) / 1000).toFixed(3), ...a);

/** Switch the node on and off if it is a switch, read it back and identify it, logging what it reports. */
async function exercise(n) {
	try {
		const sw = n.commandClasses["Binary Switch"];

		log("lifeline", JSON.stringify([...d.controller.getAssociations({ nodeId: n.id })]));
		for (const on of sw.isSupported() ? [true, false] : []) {
			log("switch set", on, JSON.stringify(await sw.set(on)));
			log("switch get", JSON.stringify(await sw.get()));
		}
		log("identify", JSON.stringify(await n.commandClasses.Indicator.identify()));
	} catch (e) {
		log("exercise failed:", e.message);
	}
}

const d = new Driver(port, {
	storage: { cacheDir: here("./cache") },
	logConfig: { enabled: true, level: "debug", logToFile: true,
		     filename: here("./zwave-%DATE%.log"), forceConsole: false },
	rf: { region: RFRegion.Europe },
	securityKeys: networkKeys(),
});
d.on("error", (e) => log("error", e.message));
d.once("driver ready", async () => {
	const c = d.controller;

	log("controller: sdk", c.sdkVersion, "home", c.homeId?.toString(16), "node", c.ownNodeId,
	    "nodes", [...c.nodes.keys()]);
	c.on("inclusion stopped", () => log("inclusion stopped"));
	c.on("exclusion stopped", () => log("exclusion stopped"));
	c.on("node removed", (n) => log("node removed", n.id));
	c.on("node added", (n, r) => {
		log("node added", n.id, JSON.stringify(r));
		n.on("interview stage completed", (_n, stage) => log("interview stage", stage));
		n.on("interview failed", (_n, a) => log("interview failed", a.errorMessage));
		n.on("value updated", (_n, a) => log("value updated", a.commandClassName,
			a.property, a.prevValue, "->", a.newValue));
		n.on("interview completed", async () => {
			log("security class", SecurityClass[n.getHighestSecurityClass()]);
			log("interview completed:", n.deviceClass?.generic?.label,
			    [...n.getSupportedCCInstances()].map((cc) => cc.constructor.name).join(" "));
			await exercise(n);
		});
	});
	for (const n of c.nodes.values()) {
		n.on("value updated", (_n, a) => log("value updated", n.id, a.commandClassName,
			a.property, a.prevValue, "->", a.newValue));
	}
	if (mode === "include") {
		log(mode, await c.beginInclusion({ strategy: InclusionStrategy.Insecure }));
	} else if (mode === "include-s0") {
		log(mode, await c.beginInclusion({ strategy: InclusionStrategy.Security_S0 }));
	} else if (mode === "include-s2") {
		const auth = [SecurityClass.S2_Authenticated, SecurityClass.S2_AccessControl];

		log(mode, await c.beginInclusion({
			strategy: InclusionStrategy.Security_S2,
			userCallbacks: {
				grantSecurityClasses: async (req) => {
					log("requested", JSON.stringify(req));
					return { ...req, securityClasses: req.securityClasses.filter(
						(s) => pin || !auth.includes(s)) };
				},
				validateDSKAndEnterPIN: async (dsk) => {
					log("DSK", dsk, "PIN", pin);
					return pin ?? false;
				},
				abort: () => log("S2 bootstrapping aborted"),
			},
		}));
	} else if (mode === "smartstart") {
		const info = await parseQRCodeString(pin);

		log("provisioning", info.dsk, "classes", JSON.stringify(info.securityClasses));
		c.provisionSmartStartNode(info);
		log("SmartStart listening", await c.enableSmartStart());
	} else if (mode === "multicast") {
		const g = c.getMulticastGroup(pin.split(",").map(Number));

		for (const on of [true, false, true, false]) {
			try {
				log("multicast set", on,
				    JSON.stringify(await g.commandClasses["Binary Switch"].set(on)));
			} catch (e) {
				log("multicast set", on, "failed:", e.message);
			}
			await new Promise((r) => setTimeout(r, 2000));
		}
	} else if (mode === "sleepy") {
		const n = c.nodes.getOrThrow(Number(pin));
		const lock = n.commandClasses["Door Lock"];
		let on = true;

		log("frequently listening:", n.isFrequentListening);
		for (;; on = !on) {
			await new Promise((r) => setTimeout(r, SLEEPY_IDLE_MS));
			const t = Date.now();

			try {
				const res = lock.isSupported()
					? await lock.set(on ? DoorLockMode.Secured
							    : DoorLockMode.Unsecured)
					: await n.commandClasses["Binary Switch"].set(on);

				log("set", on, JSON.stringify(res), Date.now() - t, "ms");
			} catch (e) {
				log("set", on, "failed:", e.message, Date.now() - t, "ms");
			}
		}
	} else if (mode === "remove-failed") {
		for (const id of pin.split(",").map(Number)) {
			try {
				/* The controller refuses if the node answers a NOP. */
				await c.removeFailedNode(id);
			} catch (e) {
				log("remove failed node", id, "failed:", e.message);
			}
		}
		log("nodes", JSON.stringify([...c.nodes.keys()]));
	} else if (mode === "update") {
		const [id, file] = pin.split(",");
		const n = c.nodes.getOrThrow(Number(id));
		const cc = n.commandClasses["Firmware Update Meta Data"];
		const interviewed = new Promise((r) => n.once("interview completed", r));

		await n.refreshInfo();
		await interviewed;
		log("firmware", n.firmwareVersion, JSON.stringify(await cc.getMetaData()));
		n.on("firmware update progress", (_n, p) => {
			if (p.sentFragments % 200 === 0) {
				log("fragments", p.sentFragments, "of", p.totalFragments);
			}
		});
		const result = await n.updateFirmware([{ data: readFileSync(file),
							 firmwareTarget: 0 }]);

		log("update", JSON.stringify(result));
		n.once("interview completed", () => log("firmware now", n.firmwareVersion));
	} else if (mode === "exclude") {
		log(mode, await c.beginExclusion());
	}
});
await d.start();
setTimeout(async () => {
	if (mode === "smartstart") {
		d.controller.unprovisionSmartStartNode((await parseQRCodeString(pin)).dsk);
	}
	await d.destroy();
	process.exit(0);
}, Number(seconds) * 1000);
