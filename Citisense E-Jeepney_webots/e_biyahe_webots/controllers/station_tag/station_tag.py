"""
station_tag.py
--------------
Shared controller used by all four station-tag Robot nodes in the world
(tag_PARKSILICA, tag_ESP_CORP, tag_LILIM, tag_THIRSTOP).

This is the "virtual NFC/RFID tag" side of the simulation. A real RC522 tag
is passive (it only responds when a reader's field powers it); Webots has no
RF physics, so instead each tag CONTINUOUSLY broadcasts its own station name
over a short-range Emitter. The jeepney's Receiver (mounted under the
chassis, see jeepney_controller.py) only picks the message up once it is
physically close enough -- that's what makes detection proximity-based
rather than timer- or order-based.

Each station's Robot node name is "tag_<STATION_ID>" (set in the .wbt file).
This controller reads its own name with robot.getName() and strips the
"tag_" prefix to know which ID to broadcast -- so one script serves all four
tags; you don't need four near-duplicate files.
"""

from controller import Robot

TIME_STEP = 16

robot = Robot()
name = robot.getName()  # e.g. "tag_PARKSILICA"
station_id = name[4:] if name.startswith("tag_") else name

emitter = robot.getDevice("emitter")

message = station_id.encode("utf-8")

while robot.step(TIME_STEP) != -1:
    emitter.send(message)
