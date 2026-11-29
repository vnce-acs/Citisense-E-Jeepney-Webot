"""
jeepney_controller.py
----------------------
Main controller for the E-Biyahe line-following jeepney.

Combines:
  * PD line following using 3 downward 1x1-pixel Camera "ground sensors"
    (the standard Webots technique for simulating an IR line-sensor array --
    there is no native "line sensor" device).
  * Virtual RFID/NFC station detection using a Receiver mounted under the
    chassis, listening for the Emitter broadcast by whichever station tag
    (see controllers/station_tag/station_tag.py) is currently within range.
    Detection is therefore physical-proximity based, not timer/order based.
  * A front HC-SR04-equivalent DistanceSensor for obstacle stopping.
  * A small state machine tying it all together.
  * A simulated OLED (Display device) and 3 LEDs mirroring the physical
    jeepney's indicators.

Target Webots version: R2023b Python API.

------------------------------------------------------------------------
TUNABLE PARAMETERS (Part 4 of the tutorial) -- all in one place below.
------------------------------------------------------------------------
"""

from controller import Robot, Camera

# ============================================================================
# TUNABLE PARAMETERS
# ============================================================================
TIME_STEP = 16  # ms, must match (or be a multiple of) WorldInfo.basicTimeStep

# -- Motors --
BASE_SPEED = 4.0          # rad/s, forward cruising speed of each wheel
MAX_SPEED = 8.0           # rad/s, hard clamp (RotationalMotor maxVelocity is 25)

# -- Line sensors / PD control --
# IMPORTANT: these two are intensity values where intensity = 255 - grayscale
# (so higher = darker). They are NOT the same thing, and conflating them was
# the bug that made the robot drive straight through corners in testing:
#   FLOOR_INTENSITY: roughly what a sensor reads over bare floor (not black
#                     line). Your floor is a mid-gray, not pure white, so
#                     this is well above 0 -- print the raw values (see
#                     README "Calibrating the line sensors") and set this to
#                     match what you actually see.
#   ON_LINE_THRESHOLD: a single sensor counts as "seeing the line" only when
#                     its intensity clears this bar, comfortably above
#                     FLOOR_INTENSITY and comfortably below the line's own
#                     (near-black) intensity.
FLOOR_INTENSITY = 171       # MEASURED from your actual Console output: plain
                            # floor reads (171,171,171) under this scene's
                            # lighting. (Earlier guesses of 55 were wrong --
                            # this is why it kept driving straight: floor
                            # itself was already above the old threshold, so
                            # "line_seen" was true on bare floor forever.)
ON_LINE_THRESHOLD = 210     # must sit between FLOOR_INTENSITY (171, measured)
                            # and the true line reading (not yet measured --
                            # see README "Confirm the line reading" to get
                            # the real number and tighten this further)
KP = 0.06                 # proportional gain (speed units per error unit)
KD = 0.25                 # derivative gain
SENSOR_POSITIONS = (-1.0, 0.0, 1.0)  # left, center, right, for weighted centroid

# -- Lost-line handling --
LOST_LINE_STEPS = 12      # consecutive steps with no line seen -> LINE_LOST
SEARCH_TURN_SPEED = 2.5    # rad/s used while spinning in place to re-find line
SEARCH_TIMEOUT_STEPS = 300  # ~4.8s; give up spinning and just creep forward

# -- Obstacle avoidance --
OBSTACLE_RAW_THRESHOLD = 70   # sensor value below this ~ object closer than ~7cm

# -- RFID / stations --
ROUTE = ["PARKSILICA", "LILIM", "THIRSTOP", "ESP_CORP"]  # configurable!
# Which stations in ROUTE the jeepney actually stops at (subset -> express
# service; here we stop at all of them). Non-stop stations still update the
# "current station" display, they just don't trigger a dwell.
STOP_AT = set(ROUTE)
DWELL_STEPS = 60           # ~1s paused at a station before resuming
STABLE_LINE_STEPS = 10     # consecutive steps with the line seen before an RFID
                           # detection is accepted (RFID guard, see
                           # rfid_guard_active()); ~0.16s
TAG_COOLDOWN_STEPS = 20    # steps of "no signal" required before a tag can
                           # be registered again (prevents double-counting
                           # one pass, allows re-registering on the next lap)

# ============================================================================
# STATE MACHINE CONSTANTS
# ============================================================================
INITIALIZING = "INITIALIZING"
FOLLOWING_LINE = "FOLLOWING_LINE"
DETECTING_STATION = "DETECTING_STATION"
STATION_IDENTIFIED = "STATION_IDENTIFIED"
STOPPED_AT_STATION = "STOPPED_AT_STATION"
OBSTACLE_DETECTED = "OBSTACLE_DETECTED"
LINE_LOST = "LINE_LOST"
RESUMING = "RESUMING"


class Jeepney:
    def __init__(self):
        self.robot = Robot()

        # ---- Motors ----
        self.left_motor = self.robot.getDevice("left_wheel_motor")
        self.right_motor = self.robot.getDevice("right_wheel_motor")
        self.left_motor.setPosition(float("inf"))
        self.right_motor.setPosition(float("inf"))
        self.left_motor.setVelocity(0.0)
        self.right_motor.setVelocity(0.0)

        # ---- Ground (line) sensors ----
        self.gs_left = self.robot.getDevice("ground_sensor_left")
        self.gs_center = self.robot.getDevice("ground_sensor_center")
        self.gs_right = self.robot.getDevice("ground_sensor_right")
        for cam in (self.gs_left, self.gs_center, self.gs_right):
            cam.enable(TIME_STEP)

        # ---- Ultrasonic ----
        self.ultrasonic = self.robot.getDevice("ultrasonic_front")
        self.ultrasonic.enable(TIME_STEP)

        # ---- RFID receiver ----
        self.receiver = self.robot.getDevice("rfid_receiver")
        self.receiver.enable(TIME_STEP)

        # ---- OLED (simulated via Display) ----
        self.oled = self.robot.getDevice("oled")

        # ---- LEDs ----
        self.led_front_red = self.robot.getDevice("led_front_red")
        self.led_front_green = self.robot.getDevice("led_front_green")
        self.led_rear_red = self.robot.getDevice("led_rear_red")

        # ---- State ----
        self.state = INITIALIZING
        self.previous_error = 0.0
        self.no_line_counter = 0
        self.search_counter = 0
        self.stable_line_steps = 0   # consecutive steps with line seen (RFID guard)
        self.deferred_logged = False
        self.dwell_counter = 0
        self.no_signal_counter = TAG_COOLDOWN_STEPS  # start "cooled down"

        # The robot starts already parked AT ROUTE[0] (PARKSILICA) and
        # departs from it, so the first station it will physically reach is
        # ROUTE[1] (LILIM) -- route_index tracks "index of the next EXPECTED
        # station", so it must start at 1, not 0. (Starting it at 0 caused
        # the "[WARN] Expected PARKSILICA next, but saw LILIM" you saw --
        # harmless to the line-following itself, but wrong bookkeeping.)
        self.current_station = ROUTE[0]
        self.route_index = 1
        self.last_registered_tag = None

        self.step_count = 0

    # ------------------------------------------------------------------ #
    # Sensor reading helpers
    # ------------------------------------------------------------------ #
    def read_ground_sensors(self):
        """Return (intensity_left, intensity_center, intensity_right), where
        intensity = 255 - grayscale (so higher = darker = more "on the
        line"). Each camera is 1x1 pixel, so we always read pixel (0,0)."""
        intensities = []
        for cam in (self.gs_left, self.gs_center, self.gs_right):
            image = cam.getImage()
            gray = Camera.imageGetGray(image, cam.getWidth(), 0, 0)
            intensities.append(255 - gray)
        return intensities

    def compute_line_error(self, intensities):
        """Weighted-centroid error, classic 3-sensor line-follow formula.
        Returns (error, line_seen). error < 0 -> line is to the left,
        error > 0 -> line is to the right. line_seen=False means NONE of the
        three sensors individually cleared ON_LINE_THRESHOLD -- i.e. the
        line isn't under any of them right now, not just "floor is kind of
        dark everywhere" (that distinction was the earlier bug: summing all
        three and comparing to one combined threshold meant bare floor alone
        could look like "line seen" with the robot's floor color, so
        LINE_LOST never triggered at corners)."""
        line_seen = any(i > ON_LINE_THRESHOLD for i in intensities)
        if not line_seen:
            return 0.0, False
        # Subtract the floor baseline before weighting. With raw intensities
        # the bare-floor reading (171 per sensor) dominates the sum, so the
        # error could never exceed about +-0.115 even with the line fully
        # under an outer sensor -- far too weak to steer a 0.2 m radius
        # corner, so the robot drove off the line at every corner and the
        # LINE_LOST spin then turned it around. After subtraction the error
        # spans the full -1..+1 range the KP/KD gains were written for.
        signal = [max(0.0, i - FLOOR_INTENSITY) for i in intensities]
        total = sum(signal)
        if total <= 0.0:
            return 0.0, False
        weighted = sum(w * v for w, v in zip(SENSOR_POSITIONS, signal))
        return weighted / total, True

    def obstacle_ahead(self):
        return self.ultrasonic.getValue() < OBSTACLE_RAW_THRESHOLD

    def read_rfid(self):
        """Drain the Receiver queue and return the most recent station id
        heard this step, or None if nothing was received."""
        station = None
        while self.receiver.getQueueLength() > 0:
            data = self.receiver.getBytes()
            station = data.decode("utf-8")
            self.receiver.nextPacket()
        return station

    # ------------------------------------------------------------------ #
    # Actuation helpers
    # ------------------------------------------------------------------ #
    def drive(self, left_speed, right_speed):
        left_speed = max(-MAX_SPEED, min(MAX_SPEED, left_speed))
        right_speed = max(-MAX_SPEED, min(MAX_SPEED, right_speed))
        self.left_motor.setVelocity(left_speed)
        self.right_motor.setVelocity(right_speed)

    def stop(self):
        self.drive(0.0, 0.0)

    def line_follow_step(self):
        intensities = self.read_ground_sensors()
        error, line_seen = self.compute_line_error(intensities)

        if not line_seen:
            self.no_line_counter += 1
            self.stable_line_steps = 0
        else:
            self.no_line_counter = 0
            self.stable_line_steps += 1

        if self.no_line_counter >= LOST_LINE_STEPS:
            self._debug_print(intensities, error, line_seen, None, None)
            return None  # signal caller to transition to LINE_LOST

        # PD control: turn = Kp*error + Kd*d(error)/dt
        derivative = error - self.previous_error
        self.previous_error = error
        turn = KP * error * BASE_SPEED * 10 + KD * derivative * BASE_SPEED * 10
        # (scaling factors above keep default gains in a friendly 0-1 range;
        #  tune KP/KD directly if you prefer a cleaner formula)

        left_speed = BASE_SPEED + turn
        right_speed = BASE_SPEED - turn
        self.drive(left_speed, right_speed)
        self._debug_print(intensities, error, line_seen, left_speed, right_speed)
        return error

    def _debug_print(self, intensities, error, line_seen, left_speed, right_speed):
        """Prints a compact diagnostic line roughly every 0.3s. This is the
        fastest way to tell WHICH part of the pipeline is actually wrong
        (sensing vs. decision vs. actuation) instead of guessing -- if you
        report a problem again, paste ~20 lines of this output and we can
        pinpoint it instead of iterating blind."""
        if self.step_count % 20 != 0:
            return
        l, c, r = intensities
        print(f"[DEBUG] step={self.step_count:5d} state={self.state:16s} "
              f"gs(L,C,R)=({l:5.1f},{c:5.1f},{r:5.1f}) "
              f"line_seen={line_seen!s:5s} error={error:+.3f} "
              f"no_line_ctr={self.no_line_counter:2d} "
              f"speeds(L,R)=({left_speed},{right_speed}) "
              f"ultrasonic={self.ultrasonic.getValue():.1f}")

    # ------------------------------------------------------------------ #
    # Display / LEDs
    # ------------------------------------------------------------------ #
    def update_oled(self, rfid_status="--"):
        next_station = ROUTE[(self.route_index + 1) % len(ROUTE)]
        self.oled.setColor(0x000000)
        self.oled.fillRectangle(0, 0, self.oled.getWidth(), self.oled.getHeight())
        self.oled.setColor(0xFFFFFF)
        self.oled.drawText("E-BIYAHE", 2, 2)
        self.oled.drawText(f"At: {self.current_station or '--'}", 2, 16)
        self.oled.drawText(f"Next: {next_station}", 2, 28)
        self.oled.drawText(f"St: {self.state[:14]}", 2, 40)
        self.oled.drawText(f"RFID: {rfid_status}", 2, 52)

    def update_leds(self):
        blink_on = (self.step_count // 15) % 2 == 0  # ~0.24s period blink
        if self.state == FOLLOWING_LINE:
            self.led_front_green.set(1)
            self.led_front_red.set(0)
            self.led_rear_red.set(0)
        elif self.state in (DETECTING_STATION, STATION_IDENTIFIED):
            self.led_front_green.set(1 if blink_on else 0)
            self.led_front_red.set(1 if blink_on else 0)
        elif self.state == STOPPED_AT_STATION:
            self.led_front_green.set(0)
            self.led_front_red.set(1)
            self.led_rear_red.set(1)
        elif self.state in (OBSTACLE_DETECTED, LINE_LOST):
            self.led_front_green.set(0)
            self.led_front_red.set(1 if blink_on else 0)
            self.led_rear_red.set(1 if blink_on else 0)
        else:  # INITIALIZING / RESUMING
            self.led_front_green.set(1)
            self.led_front_red.set(1)
            self.led_rear_red.set(0)

    # ------------------------------------------------------------------ #
    # RFID bookkeeping (duplicate prevention + route logic)
    # ------------------------------------------------------------------ #
    def process_rfid(self, heard_station):
        if heard_station is not None:
            self.no_signal_counter = 0
            if heard_station != self.last_registered_tag:
                self.last_registered_tag = heard_station
                return heard_station  # a genuinely NEW detection this pass
            return None  # same tag, still in range: NOT a new detection
        else:
            self.no_signal_counter += 1
            if self.no_signal_counter >= TAG_COOLDOWN_STEPS:
                # far enough from any tag now; allow the next encounter
                # (e.g. next lap over the same station) to register again
                self.last_registered_tag = None
            return None

    def rfid_guard_active(self):
        """True while station detections must NOT be accepted: during
        LINE_LOST recovery, or until the line has been continuously seen for
        STABLE_LINE_STEPS steps (so a read made while the robot is still
        unsettled right after recovery is also refused)."""
        return (self.state == LINE_LOST
                or self.stable_line_steps < STABLE_LINE_STEPS)

    def handle_new_station(self, station_id):
        if station_id == self.current_station:
            # Re-hearing the station we are already at/just left (e.g. after
            # a recovery spin back over its tag) must not trigger a second stop.
            print(f"[RFID] {station_id} is already the current station; ignored")
            return
        print(f"[RFID] Station detected: {station_id}")
        self.current_station = station_id

        expected = ROUTE[self.route_index % len(ROUTE)]
        # On a fixed one-way loop the physical tag order always matches
        # ROUTE's order; this check mainly guards against a mis-wired tag
        # or a reordered ROUTE list.
        if station_id != expected:
            print(f"[WARN] Expected {expected} next, but saw {station_id}. "
                  f"Updating current station anyway; route index unchanged.")

        if station_id in STOP_AT:
            self.state = STOPPED_AT_STATION
            self.dwell_counter = 0
            self.stop()
        else:
            self.state = FOLLOWING_LINE  # pass straight through

        # Advance the route pointer regardless, so "next" on the OLED is
        # always correct the following lap.
        if station_id == expected:
            self.route_index = (self.route_index + 1) % len(ROUTE)

    # ------------------------------------------------------------------ #
    # Main loop
    # ------------------------------------------------------------------ #
    def run(self):
        print("[INIT] All devices initialized.")
        self.state = FOLLOWING_LINE

        while self.robot.step(TIME_STEP) != -1:
            self.step_count += 1

            heard_station = self.read_rfid()
            rfid_status = heard_station or "--"
            if heard_station is not None and self.rfid_guard_active():
                # DEFERRED, not latched: process_rfid() is skipped entirely so
                # its latch/cooldown stay untouched. If the tag is still in
                # range once the line is stable again it registers normally.
                new_station = None
                rfid_status = "IGNORED"
                if not self.deferred_logged:
                    print(f"[RFID] {heard_station} ignored (state={self.state}, "
                          f"stable_line_steps={self.stable_line_steps}); deferred")
                    self.deferred_logged = True
            else:
                if heard_station is None:
                    self.deferred_logged = False
                new_station = self.process_rfid(heard_station)

            if new_station is not None:
                self.handle_new_station(new_station)

            if self.state == STOPPED_AT_STATION:
                self.stop()
                self.dwell_counter += 1
                if self.dwell_counter >= DWELL_STEPS:
                    self.state = RESUMING

            elif self.state == RESUMING:
                # Dwell finished. Drop stale PD memory from before the stop
                # (otherwise the first derivative term kicks the robot) and
                # hand control to line_follow_step(), which computes motor
                # speeds from the CURRENT ground-sensor readings.
                intensities = self.read_ground_sensors()
                error, line_seen = self.compute_line_error(intensities)
                self.previous_error = error if line_seen else 0.0
                self.no_line_counter = 0
                print(f"[RESUME] {self.current_station}: dwell done, line_seen={line_seen}")
                self.state = FOLLOWING_LINE

            elif self.state in (FOLLOWING_LINE, DETECTING_STATION, STATION_IDENTIFIED):
                if self.obstacle_ahead():
                    self.state = OBSTACLE_DETECTED
                    self.stop()
                else:
                    result = self.line_follow_step()
                    if result is None:
                        self.state = LINE_LOST
                        self.search_counter = 0
                        self.stable_line_steps = 0
                    else:
                        self.state = FOLLOWING_LINE

            elif self.state == OBSTACLE_DETECTED:
                if not self.obstacle_ahead():
                    self.state = FOLLOWING_LINE
                else:
                    self.stop()

            elif self.state == LINE_LOST:
                self.search_counter += 1
                # spin slowly toward the side the line was last seen on
                direction = 1.0 if self.previous_error >= 0 else -1.0
                self.drive(direction * SEARCH_TURN_SPEED,
                           -direction * SEARCH_TURN_SPEED)
                intensities = self.read_ground_sensors()
                _, line_seen = self.compute_line_error(intensities)
                if self.step_count % 20 == 0:
                    print(f"[DEBUG] step={self.step_count:5d} state=LINE_LOST "
                          f"search_ctr={self.search_counter:4d} "
                          f"gs={tuple(round(i, 1) for i in intensities)} "
                          f"line_seen={line_seen}")
                if line_seen:
                    self.no_line_counter = 0
                    self.state = FOLLOWING_LINE
                elif self.search_counter >= SEARCH_TIMEOUT_STEPS:
                    # give up spinning, creep forward and keep trying
                    self.drive(BASE_SPEED * 0.3, BASE_SPEED * 0.3)

            self.update_leds()
            if self.step_count % 4 == 0:  # OLED doesn't need every tick
                self.update_oled(rfid_status)


if __name__ == "__main__":
    Jeepney().run()
