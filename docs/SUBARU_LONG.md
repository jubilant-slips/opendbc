# Adding a pre-global Subaru to openpilot longitudinal

openpilot longitudinal is available on pre-global Subarus with an entry in `LONG_TUNE` ([longitudinal.py](../opendbc/car/subaru/longitudinal.py)). Each entry is measured on one engine and only turns on for that engine's firmware. A car sold with two engines has two entries. A new engine is a small pull request: one entry, and the drives that back it up.

This covers pre-global cars (2015-19 Outback, 2015-18 Legacy, 2017-18 Forester). So far only the 2.5i of a 2019 Outback has an entry. Global Subarus use different messages and need their own controller and safety code.

## 1. Record stock drives

Leave openpilot longitudinal off, so EyeSight controls the speed. Upload all logs.

| Drive | What to do | What it gives |
| --- | --- | --- |
| Stock cruise | 30 minutes or more with EyeSight cruise on, at every speed from 20 mph to highway. Include steady cruising, set speed changes in both directions, and following a lead to a stop and away again. | `throttle_hold`, `throttle_gain`, `throttle_step`, `rpm_hold`, `rpm_gain`, brake response |
| Coasting | Cruise off, both feet off the pedals, on an empty flat road. Several runs from highway speed down to a crawl. | `coast_accel`, `throttle_closed_decel` |

Also note the engine, transmission, model year, and engine firmware (`carParams.carFw`).

## 2. Check that the car matches

From the stock drives, before sending anything to the car:

- `ES_Distance.Signal1` is always 1. On the 2019 Outback, 2 commands full throttle.
- `Cruise_Throttle` in `ES_Distance` is 1818 when cruise is inactive and 808 with the throttle closed.
- `Brake_Type` is 7 bytes, and `Brake_Type` and `Throttle` have odd parity over the whole frame.
- `ES_Brake` never sets bits 16, 19 or 27 during normal ACC braking. These mark EyeSight's AEB, and safety relies on them to let it through.

If one of these is different, the car needs more than a tune.

## 3. Add the tune

Remove road grade from the measured acceleration before fitting. Say in a comment which tables were measured and which were copied from another car.

`TestSubaruLongTune` checks each entry. The one to watch is `test_acceleration_at_safety_limit`: at the most throttle safety allows, the car has to stay under 2 m/s². If it doesn't, the car needs its own limit in `subaru_preglobal.h`, with safety tests. Engines that need more throttle than the limit allows, such as the 3.6R, need one too. Don't change the table to make the test pass.

## 4. Drive it

Drive the exact commit in the pull request, with logs of:

- A [longitudinal maneuver report](https://github.com/sunnypilot/sunnypilot/tree/master/openpilot/tools/longitudinal_maneuvers), on an empty road or lot. Set the cruise speed to at least 35 mph, because EyeSight still acts on it.
- Five or more stops behind a lead, some long enough for EyeSight to hold the car, each followed by pulling away. No cruise faults.
- Following below 20 mph without cruise canceling.
- 30 minutes of normal driving without an EyeSight fault.

**Never try to trigger AEB on the road.** Logged events can be replayed through the safety model, see `test_logged_aeb_events`. If your car records a real one, please share it.

## 5. Open the pull request

Include the dongle ID, a route for each item above, the maneuver report, the engine firmware, and plots of the measured data against the tables.
