# Bluetooth Classic on the ESP32-S3
Fully inspired by (and based on) [the work over the past few months](https://github.com/ernimen7/esp32-p4-c6-le-audio) to bully the BLE radio on the ESP32-C6 into providing Bluetooth Classic functionality via a semi-soft baseband, this repo provides a proof of concept for A2DP on the much more widespread ESP32-S3.

The demo artifact(s) should work on any S3 with its aerial wired up, including a build that works with those rare S3s without 4/8MB PSRAM on module. It provides a serial console for scanning, pairing, and tone playback.

There's no reason this PoC wouldn't extend to other common profiles (HID, HFP, AVRCP) though it's A2DP that I've always found myself needing and not having with the S3 so that's where I began.

### Performance
While the PoC lib tries very hard to be minimally demanding it's inevitable that it's slower doing in software what the original ESP32 or the S31 do in hardware (or that can be offloaded to an C5/C6 acting as a co-processor as for ernimen7's own work).

44.1KHz stereo SBC at bitpool 35 ("reasonable quality") sits at around 10% of one core, which is either not very much or a lot depending on your use case but clearly a lot more than simply feeding a fully hardware-based peripheral.

### Vibe comment
The initial register-banging investigation of the S3 BLE radio and the eventual fleshing out from an extremely flaky demo into a somewhat less flaky demo with a more consistent API, a testing framework, and a less painful path to project integration were all heavily supported by AI agents. Beyond supervising overall direction in undertaking those tasks I've taken care that the models involved respect conventions on inline credit and especially licensing.
