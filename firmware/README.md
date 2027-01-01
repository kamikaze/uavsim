# Board software for the PyBoard v1.1

MicroPython scripts for the UAV dashboard. They are a port of `uav.py` from
[pyboard-examples](https://github.com/kamikaze/pyboard-examples) and need only the official
MicroPython release. They were tested against v1.29.0.

The board reads its sensors, works out the attitude and position of the aircraft, and shows them on the OLED. The desktop app
can simulate any of the sensors, or send the exact values from FlightGear instead. The board can also
fly the aircraft from runway to runway: take off, follow a route of waypoints, and land.

## Wiring

| Part | Connection |
| --- | --- |
| SSD1322 OLED, 256x64, 4-wire SPI | SCK Y6, MOSI Y8, DC Y2, RES Y1, CS Y5 |
| ICM-42688-P gyroscope and accelerometer, SPI | SCK X6, MISO X7, MOSI X8, CS X5 |
| LSM303DLHC compass, BMP280 barometer, MS4525DO pitot sensor, Benewake TF-Luna laser, I2C | SCL Y9, SDA Y10. Also connect pin 5 of the laser to ground, which selects I2C |
| ATGM336H GPS receiver, serial port | TX of the board X1, RX X2 |
| Servos: throttle, aileron, elevator, rudder | X3, X4, X9, X10 |

Only the OLED is needed while the app simulates the sensors. Change the pins in `board/config.py`.

## Aircraft

The speeds, the gains and the flight plan that is built in belong to an aircraft, so they are in a file of their own. The first lines
of `board/config.py` choose it:

| File | Aircraft | In FlightGear |
| --- | --- | --- |
| `board/f35_foam.py` (chosen) | Foam F-35 with a 70 mm ducted fan, wingspan 82 cm, 2.6 kg | `f35-foam`, [comes with this repository](../docs/board-commands.md#the-foam-f-35) |
| `board/t38.py` | T-38, a full-size jet | `T38` |

The app shows a warning when FlightGear flies another aircraft than the one the board is set up for. For a new aircraft, copy
`f35_foam.py`, which explains every setting.

**The flight model of the foam F-35 is an estimate.** It follows the [Freewing F-35 V3](https://motionrc.com/products/freewing-f-35-lightning-ii-v3-70mm-edf-jet-pnp-fj21612p):
only the wingspan (82 cm), the length (121 cm), the weight (2.6 kg), the 70 mm fan and the controls (no flaps) come from there.
The rest, such as thrust, lift, drag, balance and how the controls respond, is worked out or guessed. The model stalls at about 24 kt (45 km/h) and its
top speed is about 80 kt (150 km/h). The autopilot also flew and landed it with the weight, balance, thrust, drag, damping and the
effect of the controls changed one at a time, for example controls half or twice as strong. That does not replace careful first flights with lower gains.

In simulated flights the foam F-35 took off and landed with up to 8 kt of wind from the side and 20 kt from the front. At 10 kt from the side a wing
tip can touch the runway.

## Sensors

`SENSORS` in `board/config.py` says for each sensor whether the app simulates it (`'app'`) or whether it is wired to the board
(`'board'`). They can be mixed: for example a real compass with everything else simulated. Nothing else changes, because the app
sends the same bytes as the chip. `CONTROLS` does the same for the simulator and real servos.

The app also has a switch, "What the board flies by" in its Experiment tab. With exact values from FlightGear the board does not need
its sensors and flies as precisely as it can. With real servos it ignores the exact values.

| Sensor | Chip | About | Used for |
| --- | --- | --- | --- |
| `imu` | ICM-42688-P | $6 | Attitude, and the motion between two GPS positions. The autopilot needs it |
| `compass` | LSM303DLHC | A few dollars | Heading |
| `baro` | BMP280 | $2 | Height, which GPS measures less steadily |
| `airspeed` | MS4525DO, 1 psi | $58 with the tube | Speed through the air. When it fails, the speed over the ground replaces it |
| `height` | Benewake TF-Luna | $25 | Height above the ground in the last metres of the landing |
| `gps` | ATGM336H, 10 positions per second | $11 | Position and speed. The autopilot needs it |

The pitot sensor comes in several ranges. The 1 psi one is enough for 210 kt and five times finer than the 5 psi one, which matters at
the 30 to 60 kt of a foam aircraft. `AIRSPEED_RANGE_PSI` says which one it is, and the app simulates the same.

The prices are for a small board with the chip, seen in web shops in December 2026. The pitot sensor is the only one that costs much. The aircraft also
flies without it, but then it does not notice when the wind takes away its airspeed.

**Only the compass is a decision, the other chips are proposals.** For another chip, change its class in `board/drivers.py`, its
function in `board/sensors.py`, and the simulated one in `src/uavsim/sensors.py`.

Going from simulated to real:

1. Wire one sensor and set it to `'board'`. The app stops simulating it and says so.
2. Set its values in `config.py`: how the chip is mounted (`IMU_AXES`, `COMPASS_AXES`), and `COMPASS_OFFSET`. To find the offset,
   turn the aircraft in all directions and take the middle between the largest and the smallest value of each axis.
3. Compare. Let the aircraft in the simulator stand still, and look at "How far the board's own values are off" in the app.

`board/drivers.py` has the code that talks to the real chips. **It has been tested only against imitations of them, not with real
ones.** Do not connect servos to a real aircraft before you have tried every sensor on the ground.

The code that turns sensor data into attitude and position is in `board/estimator.py`. The gyroscope is followed 50 times per second.
GPS, compass and barometer slowly correct it. The aircraft should stand still, or fly straight, for the first seconds. If it does
not, the values take about half a minute to get right.

## Controls

- **Short press on USR:** next screen (flight data, attitude, compass).
- **Hold USR for one second:** switch the autopilot on or off. On the departure runway it takes off. In the air it
  flies the route.

The settings are in `board/config.py`. The app can change most of them, and the flight plan, until the next reset.
The ones of the aircraft are in [a file of its own](#aircraft). Numbers below are for the foam F-35, with the T-38 in brackets.
`TARGET_SPEED_KT` is 60 kt (500 kt), and `DEPARTURE`, `WAYPOINTS` and `ARRIVAL` are the [flight plan](#route). The height is the one the
aircraft has when you switch the autopilot on, or 50 m higher (600 m) after a take-off, until a waypoint gives another one. To hold a fixed height instead, set `TARGET_ALTITUDE_M` in metres above sea level.

On the first screen, the number in brackets after the heading is the direction to the waypoint, and the one
after the altitude is the height being held. The line with the time also shows the waypoint and the distance
to it, for example `WP 2/3 45 KM`.

- The autopilot needs position, speed and attitude. It switches off when the motion sensor or the GPS receiver stops for two seconds,
  and goes on without any of the other sensors. On the ground it
  then cuts the throttle and brakes.
- On release the ailerons go to the centre and the throttle stays where it was. The elevator stays where
  it kept the aircraft level, so take over the height yourself.
- Climbs and descents are limited to about 4 m/s (10 m/s). The board does not look at the ground on the way, so choose waypoint
  heights that clear the hills, also on the way to the approach.
- Switch off any autopilot in the simulator, because it would move the same controls.

Bank is limited to 35 degrees (25). If the aircraft rocks from side to side, lower `AILERON_PER_BANK_ERROR`.
If the nose keeps going up and down, lower `ELEVATOR_PER_PATH_ERROR` and `ELEVATOR_TRIM_RATE` together.
The green LED means that data is arriving.

## Low airspeed

When the airspeed drops below `MIN_AIRSPEED_KT`, the board gives full throttle and descends until the aircraft is a tenth faster.
The screen shows `LOW SPD`. It is 30 kt (180 kt). Set it above the stall speed of your aircraft.

## Speed and height

Speed and height are held together, because a climb costs speed and a descent gives it back. This is known as
total energy control (TECS). The code is in `board/control.py`.

- The throttle corrects the total energy: the speed error plus the height error, converted to knots. So the
  power goes up at the start of a climb, before the aircraft slows down.
- The elevator holds the height.
- When the throttle reaches a limit and that is not enough, the elevator starts to help the speed: the aircraft
  climbs or descends more slowly. It never leaves a height only to correct the speed, so a level aircraft
  with too little power still slows down.
- It aims to change the speed by no more than 1.5 m/s, about 3 knots, per second (`MAX_ACCELERATION`).

`KP`, `KI` and `KD` have the same units as before:
throttle per knot. They now act on the energy error, which is the speed error when the height is right. The old
defaults, 0.4, 0.2 and 0.1, make the throttle jump between its limits.

## Route

`WAYPOINTS` lists the points to fly to, in order. Each one has a latitude and a longitude in decimal
degrees and a height in metres above sea level:

```python
WAYPOINTS = (
    (56.51753, 21.09709, 80),
    (56.52024, 21.09533, None),  # keeps 80 m
    (56.51567, 21.07232, 60),
)
```

- The aircraft starts to climb or descend to a waypoint's height as soon as it sets off toward it.
  `None` keeps the height.
- It turns toward the next waypoint early enough to roll out on the new leg, so it cuts the corner. At
  60 kt a turn has a radius of about 140 m, and a right angle passes about 60 m inside the waypoint. At 500 kt it is 14.5 km and 6 km.
  `ROLL_SECONDS` starts the turn a little earlier, because the aircraft needs time to bank.
- It skips a waypoint that is too close to the side to turn to. Keep waypoints at least 300 m apart at 60 kt, and 30 km at 500 kt.
- After the last waypoint it lands on the arrival runway. Without one it flies over the last waypoint and then turns back
  toward it, until you switch the autopilot off.
- When you switch the holds off and on again, the route continues with the same waypoint. Reset the board
  to start from the first one.

The aircraft follows the straight line between two waypoints, also in a crosswind. The first line starts where
you switch the holds on. This is known as L1 guidance: the board aims at a point on the line some distance ahead
and banks for the circle that leads there. It uses the course from the GPS data,
because the heading is different in a crosswind.

If the aircraft weaves around the line, raise `L1_PERIOD`. If it comes back to the line too slowly, lower it.

The list of waypoints is handled in `board/route.py` and the steering in `board/guidance.py`. Like
`board/control.py`, they do not touch the hardware.

## Take-off and landing

`DEPARTURE` and `ARRIVAL` are the runways, each with the position and elevation of both ends. It is easiest to choose them in the
app. The phases are in `board/pilot.py`, and the screen and the app show the one the aircraft is in.

1. **Take-off.** The aircraft has to stand on the departure runway, at most 10 degrees and 20 m off its centre line. It gives full
   throttle, steers with the nose wheel and raises the nose at `ROTATE_SPEED_KT`. It stops again when there is no thrust, when it
   leaves the centre line, or when the runway is too short for its acceleration.
2. **Climb.** Gear and flaps go up. It turns to the first waypoint 30 m (150 m) above the runway.
3. **Route.** On the way to the arrival runway it descends and slows down in time, and puts gear and flaps out below `GEAR_SPEED_KT`.
4. **Approach.** It flies level toward the runway, 50 m (600 m) above it, and then down a glide path of 4 degrees (3) at `APPROACH_SPEED_KT`.
   When it is too far from the path, too fast or too slow below 25 m (150 m), it climbs away, flies around and tries again.
5. **Flare and rollout.** It lowers the aircraft gently to the runway, straightens the nose, brakes and stops. The foam F-35 has no brakes
   and rolls to a stop.

**The speeds have to fit the aircraft**, see [Aircraft](#aircraft). With JSBSim's T-38 model, the landings worked with up to 30 kt of
wind from the side, 25 kt from the front, 10 kt from behind, in turbulence, and with one engine from the climb on.

The height above the ground comes from the laser. The TF-Luna measures up to 8 m over a white surface but only 2.5 m over a black one, so
the simulated one sees the runway from 4 m. Until then the board goes by the height above sea level and the elevation of the runway,
which can be a few metres wrong, and descends slowly enough for that. This makes the landing longer and less soft than with
exact values. If the aircraft is not down by the middle of the runway, it climbs away and tries again.

## Installing

[The steps for the first flight](../docs/first-board-flight.md) explain this in more detail, with a flight to try it.

1. Download the latest release for `PYBV11` from https://micropython.org/download/PYBV11/
   and follow the installation steps on that page.
2. Back up the scripts that are already on the board. The next step overwrites `main.py`.
3. Compile the scripts and copy them, with the board plugged in. In this directory:

```
pip install mpremote "mpy-cross==1.29.*"
for f in board/*.py; do mpy-cross -march=armv7emsp "$f"; done
mpremote cp board/*.mpy board/main.py board/config.py board/f35_foam.py board/t38.py :
mpremote rm :main.mpy :config.mpy :f35_foam.mpy :t38.mpy
mpremote reset
```

These four files stay readable, so that you can change the settings on the board.

If the board has older `.py` files with the same names, delete them, because MicroPython prefers those. The version of `mpy-cross` has
to match the MicroPython release on the board.

Copying the `.py` files without compiling does not work any more, because the board has about 100 KB of memory and they need up to
130 KB at the start. The compiled ones need about 84 KB. Both were measured on a computer with a 32-bit build of MicroPython.

Update the app at the same time. The app shows a warning when the versions do not match.

`main.py` uses the USB serial port for flight data, so do not add `print` calls to it.
Close `mpremote` before starting the simulator, because both use the same port.

## Starting FlightGear

The holds need FlightGear to answer quickly. At its default rate the height can swing by more than
100 m, so start it as described in
[docs/board-commands.md](../docs/board-commands.md#starting-flightgear):

```
fgfs --telnet=foo,bar,100,foo,5901,bar --generic=socket,out,100,127.0.0.1,5503,udp,insgns-truth
```

Use the aircraft that the board is [set up for](#aircraft).

## Testing without a board

Run the tests with the MicroPython unix port. A word after it runs only the tests with that word in their name:

```
micropython firmware/tests/run.py
micropython firmware/tests/run.py take_off
```

## Known limits

- The board does not know the throttle position in the simulator. In the air, speed hold starts from
  `INITIAL_THROTTLE`, so the throttle can jump when you first switch it on.
- The speed that is held on the route is the speed over the ground. In a strong wind the airspeed differs by up to the wind speed.
  High up, the airspeed that the app shows is also much lower than the real speed through the air.
- It does not know the elevator position either. Height hold starts with the elevator centred, or where
  the last hold left it. Trim the aircraft for level flight first, or it can lose some height.
