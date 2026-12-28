# Plan: closing the gaps to certification

From the review in [5046.md](5046.md). The certification test cases have not been run for any
application, so this list is what reading the specifications and the code shows.

## Gaps by application

| Application | Device type | Code | Tests | User documentation (7.2.10) |
|-------------|-------------|------|-------|------------------------------|
| Light | Binary Switch, always on | none found | own suite | done, as a template |
| Siren | Binary Switch, FLiRS | none found | no suite of its own | missing |
| Door lock | Lock, FLiRS | no bolt sensor | own suite | missing |
| Door sensor | Notification Sensor, sleeping | Wake Up period (8.2.8.2) | own suite | missing |
| Serial API controller | half of a gateway | host's part is zwave-js | own suites | not reviewed |

## Steps

### 1. Code and tests, no one else needed

1. Door sensor: restart the Wake Up period on a NOP, a Request Node Information and a frame sent
   (8.2.8.2). Done when a test sends each late in the period and the sensor still answers.
2. Siren: a test suite with its configuration (Binary Switch, Battery, FLiRS).
3. Door lock: a bolt sensor input in the sample, with the mode
   "unknown" until it is read. Needs a choice of input on the board.
4. User documentation for the siren, door lock and door sensor, after the light's: Add and Remove,
   SmartStart, DSK, reset, other manufacturers, association groups, command classes with their
   security class, Supervision failures, Basic, Identify, Long Range, and for the sensor Wake Up and
   Notification types.

### 2. Boards

5. Run each application, release build, through inclusion, its commands, exclusion and a factory
   reset with zwave-js. For the siren and lock also a low battery and SmartStart.
6. Measure the current of the three battery applications. Not a clause, but it decides the product.

### 3. Needs the product's owner

7. Z-Wave Alliance membership, Manufacturer ID, access to the certification tool, a test lab.
8. Hardware: bolt and its sensor, siren, door contact, batteries; own firmware signing key.
9. Label with DSK and QR code (7.2.6.8.7).

### 4. After 7

10. Run the certification tool against each application and fix what it finds. Do this first for the
    light: what it finds in the shared stack concerns all.

## The controller

Certifying it means certifying the module with a host that meets the gateway or generic controller
device type. Decide whether that is a goal: the module alone has no more 5046 work known.
