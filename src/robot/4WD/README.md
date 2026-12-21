# 4WD traffic-sign controller

Use [robot_pi.py](robot_pi.py), [arduino_link.py](arduino_link.py) and the [Uno sketch](arduino/robot/robot.ino) together. There is one driving mode. Old launch commands with `--precision` still select this same controller. The root `testing.py` is a vision preview only.

## Run safely

1. Disconnect the motor battery and raise the chassis on a secure stand. With USB connected, upload `4WD/arduino/robot/robot.ino` to the Uno. Close Serial Monitor. Check the wheel directions [below](#wheel-directions-and-wiring) before floor use.
2. On a Raspberry Pi 4 with 64-bit Raspberry Pi OS, open the `4WD` folder. Run `bash setup_pi.sh` once on a new installation, then activate the environment:

   ```bash
   cd ~/Desktop/CV-robot/4WD
   source .venv/bin/activate
   ```

3. Check recognition with the camera only. Omit `--serial` for every dry run. The terminal prints the commands it would send. Use `q` in the preview or Ctrl+C in the terminal to exit. Add `--headless` for a terminal-only session.

   ```bash
   python robot_pi.py --source 0
   ```

4. Check the Uno port with `ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null`. For a permissions error, run `sudo usermod -aG dialout "$USER"` and sign out and back in.
5. With the wheels still raised, keep hands clear and a physical power cutoff within reach. Connect motor power. Use the actual port:

   ```bash
   python robot_pi.py --source 0 --serial /dev/ttyACM0
   ```

6. Wait for `CMD V` and `Camera: 0`. Show **Go Ahead** to start. The robot keeps driving when the sign leaves view. Show **Hinto** to stop. Use a clear, enclosed, level course with enough distance for inference delay and coasting. The robot has no obstacle sensor or distance measurement.

## How it drives

In the [STEMCITY video](https://youtube.com/shorts/8uLVes4sMRk), the car starts around 2.4 s, pivots left around 5.1–5.9 s, drives a short stretch, pivots right around 7.8–8.7 s, then stops. These are estimates from the footage. The signs determine the actual sequence. No route or travel time is scripted.

| Phase | Behavior |
| --- | --- |
| Idle (`I`) or Hinto (`S`) | Wait for three consecutive Go Ahead frames. Turn signs cannot initiate travel. |
| Forward (`F`) | Apply PWM 116/255 for 100 ms to start the wheels. Ease down to the tested cruising setting of 92/255 over 220 ms. Repeated Go signs do not restart the boost. |
| Stopped for confirmation (`B`) | The first eligible turn frame cuts wheel power. Confirm the same turn on two more fresh processed frames. If the sign disappears, remain stopped until a new turn or Go Ahead is confirmed. |
| Pivot (`L` or `R`) | Allow 80 ms to settle after confirmation. Pivot for 900 ms, easing from 95 to 115 PWM over 220 ms and back down in the last 220 ms. The forward side starts 80 ms before the reverse side to reduce backward movement. Cut power and coast for 100 ms. The Pi still checks for Hinto and No Entry. |
| Check view (`D`) | The Uno stays stopped. Discard buffered frames and wait for a new prediction. An older prediction may stop the robot but cannot restart it. **The robot resumes forward automatically** on a fresh frame without a qualifying halt sign. |
| Hinto | Immediately stop, including during a turn. Hinto persists across restarts until Go Ahead is confirmed. |
| No Entry | Immediately stop and save Hinto. Three consecutive detections at ≥80% within five processed frames confirm No Entry. A lost or unconfirmed sign also ends the run stopped. Check the course, restart and show Go Ahead when safe. |

**Detection thresholds:** `--min-area 0.05` requires a sign box covering at least 5% of the original frame. Both halt signs act at ≥45% confidence. Motion needs ≥65% and three consecutive processed frames. No Entry takes priority, then Hinto. Competing motion signs are ranked by area × confidence. After a pivot, turns are inhibited for 0.5 s; the same sign must also disappear for three processed frames before retriggering.

The preview reports inference time and progress. At 170 ms per prediction, two additional confirmations take at least 340 ms, plus camera delay. Place signs where their boxes reach the threshold with room to stop. The bundled NCNN model uses 320-pixel input. The preview accepts a camera index or a live stream, which can introduce extra latency.

## Measure speed and turn angle

The video gives no reliable distance scale. PWM controls motor power, and timing alone cannot guarantee speed or angle. This build uses no MPU6050 or wheel encoders. Measure on the intended surface with a charged battery.

These are **separate, camera-free motor tests**. Run one at a time with a physical power cutoff ready. They require idle status `I` and never release Hinto. Omit `--serial` to simulate. Test on the stand first; only test on the floor after all four wheels run correctly.

```bash
python robot_pi.py --test-forward --serial /dev/ttyACM0
python robot_pi.py --test-turn left --serial /dev/ttyACM0
python robot_pi.py --test-turn right --serial /dev/ttyACM0
```

Check directions from **behind the robot, facing the same way as the camera**. Verify forward first. Then check the tops of the tires during each pivot. The Pi uses `--turn-map swapped` by default to correct the reversed response reported on this chassis. Camera and motor tests share the same mapping.

| Requested direction | Default terminal output | Physical left tires | Physical right tires |
| --- | --- | --- | --- |
| Left | `Turn left -> CMD R` | Backward | Forward |
| Right | `Turn right -> CMD L` | Forward | Backward |

If both motor tests still turn the wrong way, repeat them with `--turn-map direct` and use that option for sign control if it fixes them. This takes effect without uploading new firmware. If the motor tests pass but a right sign prints `Turn left`, check the camera image and model label. The word after `Turn` is the requested direction; `CMD` is the actual byte sent to the Uno.

* **Forward:** The Uno cuts power after one second. Measure distance from a tape mark, including any coasting, and repeat three times. Use that distance to set sign spacing. For steady cruising speed, time a marked stretch after the initial boost and divide distance by elapsed time.
* **Straightness:** If it consistently veers left, reduce `RIGHT_PWM` by 2–3; for right drift reduce `LEFT_PWM`. Keep the wheels above their stall threshold. Avoid increasing all channels to compensate for one sticking motor.
* **Turns:** Place two tape lines at 90°. Reset the chassis to the same start mark and repeat three times each way. For consistent undershoot, add 25 ms; for overshoot subtract 25 ms. Adjust the timer for the transmitted command: `LEFT_MS` for `CMD L` and `RIGHT_MS` for `CMD R`. Both start at 900 ms.

Edit the constants under the wheel directions in [robot.ino](arduino/robot/robot.ino) and re-upload after adjustments. The Uno reports actual timed completion. The dry run uses the supplied timings.

## Wheel directions and wiring

With USB and motor power disconnected, remove the ENA/ENB jumpers that hold the L298N enable inputs high before connecting PWM. Leave the voltage regulator jumper alone. Use a common ground. All four outputs use their original polarity.

| Wheel | Enable | Direction pins | Software inversion |
| --- | --- | --- | --- |
| Front left | D5 | D3, D2 | No |
| Front right | D9 | D8, D10 | No |
| Rear left | D6 | D4, D7 | No |
| Rear right | D11 | D12, D13 | No |

With all wheels off the ground, the **top of every tire should move toward the camera** on `F` or `T`. If one turns backward, change only its `REVERSE_...` flag. If a wheel buzzes without turning, disconnect power immediately. Never push a powered wheel. Check binding, battery charge, loose terminals and the driver. To isolate one stalled motor, exchange complete motor output pairs with a working channel only with all power disconnected. If the fault follows the motor, inspect the leads, brushes and gearbox. Otherwise inspect the driver channel, enable pin and supply. Restore the original wiring before driving.

## Link and recovery

USB serial runs at 115200 baud. `?` stops and reports status. `V` must be acknowledged before motion. If the handshake fails, check that the correct sketch is installed. The Pi sends `H` every 150 ms during motion and while awaiting the new view. The Uno cuts power after 500 ms without contact. `X` disables motion without releasing Hinto. A timed turn or test returns `l`, `r` or `t` only after power is off. The Pi allows 300 ms per acknowledgment and 5 s per maneuver.

The Uno migrates a known legacy No Entry byte at EEPROM address 0 to Hinto at address 1, verifying the stop before clearing the legacy byte. An unexpected value or failed write blocks startup (`N`). Leave motor power disconnected and check firmware and EEPROM. No reset sketch is required for normal use.

## Software tests

Run from `4WD` without hardware:

```bash
python3 -m unittest discover -s tests -v
g++ -std=c++11 -Itests tests/firmware_test.cpp -o /tmp/firmware_test
/tmp/firmware_test
g++ -std=c++11 -Itests tests/reset_no_entry_test.cpp -o /tmp/reset_no_entry_test
/tmp/reset_no_entry_test
```
