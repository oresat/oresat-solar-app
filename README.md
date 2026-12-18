# oresat-solar-app

OreSat Zephyr app for the solar card.


# Building and flashing
Ensure you are in the `solar` directory (`cd src/oresat/firmware/apps/solar`) prior to building.

> NOTE:
>   The `mcxn947_solar_card` is the default. It normally does not need to be specified as shown below,
>   except for the important exception of enabling MCUboot. In that case, it is mandatory for Zephyr 4.2.0.

| Board         | Build Example                                         |
| ------------- | ----------------------------------------------------- |
| mcxn947_solar_card | `west build -p always -b mcxn947_solar_card/mcxn947/cpu0 -- -DCONFIG_MCUBOOT_ALLOWED=n` |
| mcxn947_solar_card with shell | `west build -p always -b mcxn947_solar_card/mcxn947/cpu0 -- -DEXTRA_CONF_FILE=overlay_shell.conf -DCONFIG_MCUBOOT_ALLOWED=n` |
| mcxn947_solar_card with MCUboot | `west build -p always -b mcxn947_solar_card/mcxn947/cpu0 --sysbuild -- -DBOARD_ROOT=$PWD` |

> NOTE: the section below only gives general instructions. Specific steps below (like for setting the CAN node id) are self-contained
>   in the section.

# Building and flashing without the bootloader
This runs the build and the flash faster when working in the lab.
However, this will of course not be able to be remotely updated over
CAN.

## First build

For the first build, or when previously running with the bootloader:
```
$ west build -p
$ west flash --erase
```

> NOTE: the `--erase` option will lose the settings data that stores a
>  non-default CAN node id.

## Subsequent builds:
```
$ west build
$ west flash
```

#### Flashing

Flashing is done via [probe-rs](probe.rs). Follow their [installation instructions](https://probe.rs/docs/getting-started/installation/).
Once installed, follow their [probe setup instructions](https://probe.rs/docs/getting-started/probe-setup/).

If you have previously installed probe-rs and are on an old version (v<0.32), make sure you follow their uninstalling procedure and use their most up-to-date release.

Flash the build using `west flash`.

To fully erase before flashing, do `west flash --erase`

#### pyOCD

Alternatively, flashing or debugging can be done with [pyOCD](github.com/pyocd/pyocd). By default pyOCD does not have support for the mcxn947.
However, it can be added via a [device family pack](https://support.arm.com/documentation/109350/v6/CMSIS/Basic-concepts/CMSIS-Pack) (DFP). Installing DFPs is accomplished using `cpackget`,
a command line Open-CMSIS-Pack package installer.

If you haven't already, install or upgrade to the latest version of pyOCD (>=0.47.0).

##### Setting up cpackget and Downloading the DFP

Go to the [releases page](https://github.com/Open-CMSIS-Pack/cpackget/releases) and download a stable version. Extract and copy the `cpackget` executable into a location on your path.

Do `cpackget` in a terminal to ensure it has worked. You should see something like:

```sh
cpackget version 2.3.0 (C) 2021-2023 Linaro, 2024-2026 Arm Ltd.
```

Along with some help text. To download the device family pack for our mcxn947, do this in a terminal:

```sh
cpackget add NXP::MCXN947_DFP
```

You should see output like this:

```sh
I: Adding pack "NXP::MCXN947_DFP"
I: Extracting files to /home/will/distroboxes/oresat-zephyr/.cache/arm/packs/NXP/MCXN947_DFP/26.09.00...
```

Take note of where it extracted the files to. It should be `$HOME/.cache/arm/packs/`. pyOCD needs to know where these packs are located, so add this to your .bashrc:

```sh
export CMSIS_PACK_ROOT=$HOME/.cache/arm/packs
```

If it extracted elsewhere, you may want to look into why, but ultimately $CMSIS_PACK_ROOT needs to be set to where the packs are located.

##### Using pyOCD with west

Flashing:
```sh
west flash -r pycod
```

Debugging:
```sh
west debug -r pyocd
```

RTT:
```sh
west rtt -r pyocd
```

##### When You Might Want to Use pyOCD Instead of probe-rs

At the time of writing `probe-rs` does not support [rtos aware debugging](https://www.segger.com/products/debug-probes/j-link/tools/j-link-gdb-server/thread-aware-debugging/) while `pyOCD` does.
`pyocd`, as it is a more mature tool than `probe-rs`, also has additional features like `pyocd commander` that may at times be useful.

`probe-rs` is selected as the default runner because it supports the mcxn947 without any additional DFP management.

# Setting the CAN node id
This can be done through a terminal with the Zephyr shell enabled.

This requires three steps in practice:
1. Build and flash with the `overlay_shell.conf` configuration file applied
1. Enter the CAN node id in the terminal
1. Build and flash again without the `overlay_shell.conf` without erasing the chip

## Enabling the shell
Do a build with the `overlay_shell.conf` file as a parameter to `west build`:
```
$ west build -p always -b mcxn947_solar_card/mcxn947/cpu0 -- -DEXTRA_CONF_FILE=overlay_shell.conf -DCONFIG_MCUBOOT_ALLOWED=n
```
Flash as explained earlier.

## Using the shell
The terminal will continue to show whatever log messages are currently enabled.
But it will also show, at the bottom of the scroll, a prompt:
```
uart:~$ nodeid
```
Enter `help` for help.
Enter `nodeid`<enter> to see the current nodeid.
Change the node id by entering `nodeid <N>` where N is the desired node id in decimal.

## Rebuilding to remove shell
Build again, using whatever options you need as explained in the document.

> NOTE: do not use the `--erase` parameter with `west flash` or you will lose the change you
>   just made with the shell.

# Building and flashing with bootloader
```
$ west build -p -b mcxn947_solar_card/mcxn947/cpu0 --sysbuild -- -DBOARD_ROOT=$PWD
$ west flash --erase
```
This will build two binaries: one for the bootloader, and one for the application.
The flashing step will be done automatically in two parts to flash these two binaries.

> NOTE: The app flashing step will run slowly: this is normal.

## CAN flashing script
The `flash_canopen.py` script can be used to test flashing over CAN on the desktop.

```
	 $python3 flash_canopen.py --help
usage: flash_canopen.py [-h] [--serial-port SERIAL_PORT] [--channel CHANNEL] [--bitrate BITRATE] [--node-id NODE_ID] [--bin BIN_PATH] [--block-transfer] [--download-buffer-size DOWNLOAD_BUFFER_SIZE]
						 [--status-timeout STATUS_TIMEOUT] [--bootup-timeout BOOTUP_TIMEOUT] [--sdo-timeout SDO_TIMEOUT] [--sdo-retries SDO_RETRIES] [--confirm] [--no-confirm] [--request-crc]
						 [--throttle-delay THROTTLE_DELAY] [--debug]

options:
  -h, --help            show this help message and exit
  --serial-port SERIAL_PORT
  --channel CHANNEL
  --bitrate BITRATE
  --node-id NODE_ID
  --bin BIN_PATH
  --block-transfer
  --download-buffer-size DOWNLOAD_BUFFER_SIZE
  --status-timeout STATUS_TIMEOUT
  --bootup-timeout BOOTUP_TIMEOUT
  --sdo-timeout SDO_TIMEOUT
  --sdo-retries SDO_RETRIES
  --confirm
  --no-confirm
  --request-crc
  --throttle-delay THROTTLE_DELAY
  --debug               Enable verbose CAN logging
```

This example flashes the mag app firmware to a CANable adapter on ttyACM1, where the mag card is running
the default CAN id of 124.
```
$ python3 flash_canopen.py --serial-port /dev/ttyACM1 --bin  build/mag/zephyr/zephyr.signed.bin --node-id 124
```
> NOTE: The CAN id must be changed to the proper one for this card before the
>   C3 can access it.
