# Plan: closing the gaps to certification

From the review in [5046.md](5046.md). The certification test cases have not been run for any
application, so this list is what reading the specifications and the code shows.

## Gaps by application

| Application | Device type | Open |
|-------------|-------------|------|
| Light | Binary Switch, always on | none found |
| Siren | Binary Switch, FLiRS | none found |
| Door lock | Lock, FLiRS | a real bolt and its sensor (`sw0` stands in) |
| Door sensor | Notification Sensor, sleeping | Long Range not tried |
| Serial API controller | half of a gateway | host's part is zwave-js |

## Steps

### 1. Code, tests and documentation (done)

1. Door sensor: a NOP, a Request Node Information and a frame sent restart the Wake Up period.
2. Siren: a test of its configuration.
3. Door lock: the bolt sensor.
4. User documentation for the siren, door lock and door sensor.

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
