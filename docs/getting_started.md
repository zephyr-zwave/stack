# Getting started

From a fresh Ubuntu 24.04 to the light sample running on a board, and to the tests running
without one. It follows Zephyr's
[Getting Started Guide](https://docs.zephyrproject.org/latest/develop/getting_started/index.html).
Only **Ubuntu 24.04 on x86-64** is supported.

You need access to the private repositories in [`west.yml`](../west.yml), and an SSH key that
GitHub knows ([how to add one](https://docs.github.com/en/authentication/connecting-to-github-with-ssh)).
Check it with:

```shell
ssh -T git@github.com
```

## 1. Update the system and install the dependencies

```bash
sudo apt update
sudo apt upgrade
sudo apt install --no-install-recommends git openssh-client cmake ninja-build gperf ccache \
  device-tree-compiler wget xz-utils file make gcc g++ gcc-multilib g++-multilib \
  python3-dev python3-venv
```

## 2. Get the code and the Python dependencies

The workspace is `~/zwaveproject`; another path works too.

```bash
python3 -m venv ~/zwaveproject/.venv
source ~/zwaveproject/.venv/bin/activate
pip install west
west init -m git@github.com:Yagoor/zephyr-zwave.git --mr main ~/zwaveproject
cd ~/zwaveproject
west update
west packages pip --install
west zephyr-export
```

In every new terminal, activate the environment again:
`source ~/zwaveproject/.venv/bin/activate`.

## 3. Install the Zephyr SDK and the radio library

```bash
cd ~/zwaveproject
west sdk install -t arm-zephyr-eabi
west blobs fetch hal_silabs
```

## 4. Build a sample

```bash
cd ~/zwaveproject
west build -p -b zgm230_rb4205b zwave/samples/zwave/light --sysbuild
```

This is the release build of the light: no shell and no log. For the debug build, which prints the
DSK and the QR code to include the light with, add the debug configuration:

```bash
west build -p -b zgm230_rb4205b zwave/samples/zwave/light --sysbuild -- \
  -Dlight_EXTRA_CONF_FILE=../common/debug.conf
```

The other samples are in `zwave/samples/zwave`.

## 5. Flash and look at the console

The board is a BRD4205B radio board on a WSTK mainboard, connected by USB. Flashing uses the
mainboard's J-Link: install SEGGER's
[J-Link software](https://www.segger.com/downloads/jlink/) (the 64-bit `.deb` for Linux), then:

```shell
cd ~/zwaveproject
west flash
```

The console is the mainboard's serial port, at 115200 baud. Only the debug build writes to it.
Your user has to be in the `dialout` group; log out and in after adding it.

```shell
sudo apt install picocom
sudo usermod -a -G dialout $USER
picocom -b 115200 /dev/ttyACM0
```

`zwave dsk` and `zwave qr` print what a controller needs to include the light. Leave with
`Ctrl-a Ctrl-x`.

## 6. Run the tests, without a board

The tests run on a simulated board with [BabbleSim](https://babblesim.github.io); see
[Tests](../README.md#tests) for what they cover.

Node.js 22 and zwave-js are for the Serial API tests; Ubuntu's own Node.js is too old.

```bash
cd ~
wget https://nodejs.org/dist/v22.22.1/node-v22.22.1-linux-x64.tar.xz
mkdir -p ~/.local/node
tar -xf node-v22.22.1-linux-x64.tar.xz -C ~/.local/node --strip-components=1
export PATH=$HOME/.local/node/bin:$PATH
```

Fetch the simulator, which `west.yml` leaves out by default, and build it once (and again when
one of its components changes):

```bash
cd ~/zwaveproject
west config manifest.group-filter -- +babblesim
west update
export BSIM_OUT_PATH=$PWD/tools/bsim BSIM_COMPONENTS_PATH=$PWD/tools/bsim/components
make -C tools/bsim everything -j "$(nproc)"
npm install --no-save zwave-js@15.34.1 @sinonjs/fake-timers@15.5.0
```

Run the tests:

```bash
ZEPHYR_TOOLCHAIN_VARIANT=host west twister -p efr32zg23_bsim --fixture bsim_multi_test \
  -T zwave/tests
```

A new terminal needs the `export` lines above again. To run part of the tests, point `-T` at one
of the folders in `zwave/tests/bsim/zwave`.
