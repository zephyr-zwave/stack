// SPDX-License-Identifier: Apache-2.0
//
// Drive a Silicon Labs Serial API controller with zwave-js to include or exclude a node.
// Usage: node zwjs.mjs <serial port> include|exclude|listen [seconds]
// Needs `npm install zwave-js` in this folder. The debug log goes to zwave-<date>.log here.

import { Driver, InclusionStrategy, RFRegion } from "zwave-js";

const [port, mode, seconds = "120"] = process.argv.slice(2);
if (!port || !["include", "exclude", "listen"].includes(mode)) {
	console.error("usage: node zwjs.mjs <serial port> include|exclude|listen [seconds]");
	process.exit(2);
}
const here = (f) => new URL(f, import.meta.url).pathname;
const t0 = Date.now();
const log = (...a) => console.log(((Date.now() - t0) / 1000).toFixed(3), ...a);

/** Switch the node on and off, read it back and identify it, logging what it reports. */
async function exercise(n) {
	try {
		const sw = n.commandClasses["Binary Switch"];

		log("lifeline", JSON.stringify([...d.controller.getAssociations({ nodeId: n.id })]));
		for (const on of [true, false]) {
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
	} else if (mode === "exclude") {
		log(mode, await c.beginExclusion());
	}
});
await d.start();
setTimeout(async () => {
	await d.destroy();
	process.exit(0);
}, Number(seconds) * 1000);
