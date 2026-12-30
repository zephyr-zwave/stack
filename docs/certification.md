# Plan: closing the gaps to certification

From the review in [5046.md](5046.md). The certification test cases have not been run for any
application, so this list is what reading the specifications and the code shows.

## Gaps by application

| Application | Device type | Open |
|-------------|-------------|------|
| Light | Binary Switch, always on | none found |
| Siren | Binary Switch, FLiRS | none found |
| Door lock | Lock, FLiRS | a real bolt and its sensor (`sw0` stands in) |
| Door sensor | Notification Sensor, sleeping | a real door contact (`sw0` stands in) |
| Serial API controller | half of a gateway | host's part is zwave-js |

## Steps

### 1. Code, tests and documentation (done)

1. Door sensor: a NOP, a Request Node Information and a frame sent restart the Wake Up period.
2. Siren: a test of its configuration.
3. Door lock: the bolt sensor.
4. User documentation for the siren, door lock and door sensor.

### 2. Boards (done but for a low battery)

Release builds on a `zgm230_rb4205b`, with the Serial API sample as controller and zwave-js, EU:

| Application | SmartStart | Commands | Buttons | Exclusion | Factory reset | Current asleep |
|-------------|------------|----------|---------|-----------|---------------|----------------|
| Light | S2 Authenticated | switch | switches | by `sw1` | by `sw1` | always on |
| Siren | S2 Authenticated | switch, by beam | switches | by `sw1` | by `sw1` | 36 uA |
| Door lock | S2 Access Control | lock, by beam | bolt | by `sw1` | by `sw1` | 36 uA |
| Door sensor | S2 Authenticated | wake-up | door, wake-up | by `sw1` | by `sw1` | 13 uA |

- The buttons were driven through the debugger, not by hand.
- Each current is one 20 s average of the development kit's energy monitor. The lock was unlocked:
  its LED for "locked" alone takes about 0.5 mA.
- Once, after an exclusion that did not happen, the siren stopped acknowledging until it was reset.
  Not reproduced in two further tries, and the cause is not known.
- Long Range, siren and door sensor, debug and release builds, Europe, 2026-12-30: SmartStart with S2
  Authenticated and exclusion by `sw1`. The sensor woke every 60 s, three times, in the release build. The
  siren switched by beam 20 of 20 times and reported its button.
- Not done: a low battery (only simulated), Long Range in the US with these two, current in Long Range.

### 3. Protocol certification of the stack

From the Alliance's [Certification Overview](https://z-wavealliance.org/certification-overview/),
version 0.9.5 of January 2024: check the current one. Since December 2024 a consumer product on an
800 series chip, which the ZG23 is, has to be built on a certified protocol version. So this comes
before any of the applications.

7. Z-Wave Alliance membership and Manufacturer ID.
8. Ask for access to the Z-Wave Test System, which tests the MAC and network layers. Run it against
   the stack and fix what it finds.
9. Submit the stack as a protocol product, verified by a test lab: 39600 USD with the full test
   suite, 27600 USD for one region (guide prices of 2024). Long Range costs extra.

A later change of a protocol that is not the Alliance's own source code is a new certification.

The controller sample alone would then be a "hardware platform" (1600 USD): it may do nothing but
radio and Serial API, and may not be sold with uncertified software.

### 4. Needs the product's owner

10. Access to the certification tool (CTT), a test lab.
11. Hardware: bolt and its sensor, siren, door contact, batteries; own firmware signing key.
12. Label with DSK and QR code (7.2.6.8.7).

### 5. After 10, and certified only after 9

13. Run the certification tool against each application and fix what it finds. Do this first for the
    light: what it finds in the shared stack concerns all.

## The controller

On its own it is a hardware platform (step 3). A whole controller is the module with a host that
meets the gateway or generic controller device type (6600 USD). Decide whether either is a goal: the
module has no more 5046 work known.
