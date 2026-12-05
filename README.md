# AlphaBot LAB 2 — PID line following

Arduino Uno robot using five optical sensors, a custom PID controller and expanding-radius line recovery.

## Run
1. Open `ISS_Arduino_Project2/ISS_Arduino_Project2.ino` in Arduino IDE. Keep both TRSensors files beside it.
2. Select Arduino Uno and the connected serial port, then upload.
3. Place IR3 over the black line and power on. The robot starts after three seconds.

Serial Monitor: 115200 baud; newline for commands. `S` or `!` stops immediately (outside blocking calibration); `G` restarts. `R` prints readings, `C` calibrates in RAM while stopped, `W` switches line polarity, `X` reverses steering sign, `?` displays gains, `T 0.04 0 0.005` sets gains.

## Controller
- Period: 10 ms; target sensor position: 2000.
- P = 0.04, I = 0, D = 0.005; integral implementation retained for tuning.
- Three consecutive lost readings initiate search; two valid readings resume following.
- Search turns toward the last detected side, increasing inner-wheel speed over eight seconds and stopping after ten seconds if unsuccessful.

## Calibration
The tested Uno stores calibration in EEPROM (marker at 980). The `calibration/` directory preserves the measured values and raw EEPROM export. Uploading normally preserves EEPROM; a replacement board needs calibration. The C command does not save to EEPROM. On a replacement or erased Uno, stop the robot with S, run C, and sweep black and white under all five sensors for eight seconds; then use G to restart. Repeat after power cycling unless calibration has been restored to EEPROM. The JSON and text files are backups, not files that Arduino IDE uploads automatically.

## Verification
The original December 3 checkpoint was reported to pass the floor test. This cleaned source removes optional CSV tracing only; the motion and tuning logic are retained. The cleaned version has not yet been compiled or physically tested. Retest before demonstration.

The TRSensors library retains its original attribution and license notices.
