# First autopilot flight on the real PyBoard

The PyBoard flies the foam F-35 in FlightGear from take-off to landing. You need only the board and its USB cable. No sensors, and
nothing connected to servos or a motor.

These steps were flown with MicroPython 1.30 and FlightGear 2024.1.8 on a simulated board, not yet on a real one.

## 1. Prepare

The commands are for Linux. Your user needs access to the board's serial port, which usually means being in the `dialout` group.

1. Take the SD card out of the board if there is one, because the board would start from the card. Disconnect everything except
   the display. Then plug in USB.
2. Get the latest `master` of this repository and install the tools:

   ```sh
   git switch master && git pull
   uv sync
   uv tool install mpremote
   uv tool install "mpy-cross==1.29.*"
   ```

3. Back up everything on the board, because the installation overwrites `main.py`:

   ```sh
   mkdir ~/pyboard-backup
   mpremote cp -r : ~/pyboard-backup/
   mpremote df
   ```

   The last command shows the free space. The program needs about 60 KB. If there is less, delete your old files from the board once
   you have checked the backup.

## 2. Install

1. Download the standard firmware, v1.30.0 from 31 December 2026:
   [PYBV11-20261231-v1.30.0.dfu](https://micropython.org/resources/firmware/PYBV11-20261231-v1.30.0.dfu)
   ([download page](https://micropython.org/download/PYBV11)).
2. Install it with `dfu-util` from your package manager, in the folder with the download:

   ```sh
   mpremote bootloader
   sudo dfu-util --alt 0 -D PYBV11-20261231-v1.30.0.dfu
   ```

   If `mpremote bootloader` does not work, unplug the board, connect its DFU pin to the 3V3 pin next to it, and plug it in again.
   Then run the second command.
3. Remove that wire if you used it, unplug the board and plug it in again. This should print v1.30.0:

   ```sh
   mpremote exec "import sys; print(sys.version)"
   ```

4. Compile the program and copy it, starting in the folder of this repository:

   ```sh
   cd firmware
   for f in board/*.py; do mpy-cross -march=armv7emsp "$f"; done
   rm board/main.mpy board/config.mpy board/f35_foam.mpy board/t38.mpy
   mpremote cp board/*.mpy board/main.py board/config.py board/f35_foam.py board/t38.py :
   mpremote reset
   cd ..
   ```

The display should now show `NO GPS` at the top right. That is correct until FlightGear runs.

The compiler is one version older than the firmware on purpose: 1.29 is the latest full release of it, and MicroPython 1.30 reads its
files.

## 3. Connect

1. Start the app in the folder of this repository. It keeps a log of everything that it and the board send each other:

   ```sh
   UAVSIM_LINK_LOG=link.log uv run -m uavsim
   ```

   "Board" at the top right should turn green and say "Connected".
2. Start FlightGear in a second terminal, also in the folder of this repository. Put the path of your AppImage in the first line:

   ```sh
   ~/Downloads/flightgear-2024.1.8-linux-amd64.AppImage \
     --telnet=foo,bar,100,foo,5901,bar \
     --generic=socket,out,100,127.0.0.1,5503,udp,insgns-truth \
     --fg-aircraft="$PWD/flightgear" --aircraft=f35-foam \
     --airport=PHTO --runway=26
   ```

   "FlightGear" in the app should turn green, the green LED on the board should light up, and `NO GPS` on the display should change to
   `MANUAL`.

The first flight is at Hilo in Hawaii, because its scenery comes with FlightGear.

## 4. Fly

1. In the app, open the "Flight plan" tab. Next to "Take-off from", press "Choose", type `PHTO` and choose runway 26.
2. Do the same next to "Landing on", and remove the three waypoints with ✕. They belong to Liepaja, the plan that is built into the
   board.
3. Press "Send to board", then "Put the aircraft on this runway". Wait until the aircraft stands still on the runway in FlightGear.
   Press V there to look at it from outside.
4. Hold the USR button on the board for one second. Do not press RST, which restarts the board.

The aircraft takes off, turns back, lands on the same runway and stops, all in about two and a half minutes. "Autopilot" in the app
goes through "Take-off", "Climbing out", "On the route", "Approach", "Touching down", "Braking" and "Landed". Hold USR again at any
time to switch the autopilot off.

During the flight, note "Link delay" and "Lost data" in the "Monitor" tab. They were 4 to 7 ms and 0 on a simulated board. The real
one will have a longer delay, and how long is the main thing that this trial shows.

## If something goes wrong

| What you see | What to do |
| --- | --- |
| `mpremote` finds no board, or reports that access is denied | Use a USB cable that carries data. Close the app, because only one program can use the port. Check the `dialout` group, and log in again after joining it. |
| The board drive shows old files | Ignore it, and do not copy files there. Use only `mpremote`. |
| The display stays dark | The board may still be working. Check whether "Board" in the app says "Connected". If it does, the display or its wiring is the cause. |
| "Board" says "Not connected" | Look for your own `usb_mode` line in `boot.py` on the board. The app finds only the default USB mode. |
| "Board" says "Connected, but silent" | The program has stopped. Read its error as described below. |
| "Board" says "Connected, other version" | Repeat step 4 of the installation from the latest `master`. |
| "FlightGear" says "Not connected" | Check the `--telnet` option. The first start can take a few minutes. |
| "Wait for attitude, position and speed" | FlightGear is still loading or paused. Try again when the Monitor tab shows values. |
| "Not lined up on the departure runway" | Press "Put the aircraft on this runway" again. |
| The aircraft does not move, or values in the Monitor tab freeze | Restart FlightGear with the command above. Always start it at the airport of the flight plan, because moving the aircraft to a distant airport can stop the flight model. |

To read an error of the board program, close the app and run `mpremote repl`. Press Ctrl-C, then Ctrl-D to start the program again. The
error appears there. Ctrl-X leaves.

To find out why a flight went wrong, keep that error text, the file `link.log`, and the values of "Link delay" and "Lost data".

To get your old software back, copy the files from `~/pyboard-backup` to the board with `mpremote cp`.
