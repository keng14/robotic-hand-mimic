# Robotic Hand Mimic

![Robotic hand preview](preview.png)

A 3D robotic hand that copies your real hand through the webcam. Runs entirely in the browser (Three.js + MediaPipe Hand Landmarker), with a Thai/English UI, a "copy-me" pose game, and optional control of a real 5-servo hand over Bluetooth from an ESP32.

Open `index.html` over https or localhost to use the camera. The ESP32 firmware is `robot_hand_ble.ino`.

## License

MIT, see `LICENSE`.

## Before wiring a real hand

Test each servo alone with a small range first. Power the servos from their own 5V supply with a shared ground. The firmware comments list the steps.
