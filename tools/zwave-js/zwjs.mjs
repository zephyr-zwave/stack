// SPDX-License-Identifier: Apache-2.0
//
// Drive a Silicon Labs Serial API controller with zwave-js to include or exclude a node.
// Usage: node zwjs.mjs <serial port> include|exclude [seconds]
// Needs `npm install zwave-js` in this folder. The debug log goes to zwave-<date>.log here.

import { Driver, InclusionStrategy, RFRegion } from "zwave-js";

const [port, mode, seconds = "120"] = process.argv.slice(2);
if (!port || !["include", "exclude"].includes(mode)) {
	console.error("usage: node zwjs.mjs <serial port> include|exclude [seconds]");
	process.exit(2);
}
const here = (f) => new URL(f, import.meta.url).pathname;
const t0 = Date.now();
const log = (...a) => console.log(((Date.now() - t0) / 1000).toFixed(3), ...a);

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
		n.on("interview completed", () => log("interview completed:",
			n.deviceClass?.generic?.label, [...n.getSupportedCCInstances()]
				.map((cc) => cc.constructor.name).join(" ")));
	});
	log(mode, mode === "include"
		? await c.beginInclusion({ strategy: InclusionStrategy.Insecure })
		: await c.beginExclusion());
});
await d.start();
setTimeout(async () => {
	await d.destroy();
	process.exit(0);
}, Number(seconds) * 1000);
