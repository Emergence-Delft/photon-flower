# =====================================================================
#  Photonic Flower - Emergence Delft
#  LOFI PROTOTYPE: 1 LiDAR (YDLIDAR T-mini Plus) + 2 LED strips
#  STANDBY, R1/R2/R3 (= RF1/RF2/RF3) and SB/A1/A2/A3
# =====================================================================
#
# WIRING
#   LED strip 1: DA -> Grove port D7 (yellow wire)      5V -> + terminal, GND -> - terminal
#   LED strip 2: DA -> Grove port A0 (yellow wire)      5V -> + terminal, GND -> - terminal
#   LiDAR:       Grove port UART0
#                  LiDAR TX  -> yellow wire (RX of the ItsyBitsy)
#                  LiDAR RX  -> white wire  (TX of the ItsyBitsy)
#                  LiDAR 5V  -> + terminal  (must really be 4.8 - 5.2 V, measure it!)
#                  LiDAR GND -> - terminal
#                No voltage divider needed: the LiDAR already talks at 3.3 V.
#                The red wire of the Grove cable stays taped off.
#   Button:      Grove port A2
#   The LiDAR looks 360 degrees around. Each LED strip gets its own 'pie slice'
#   (sector) of that circle: see block 6. Sector 1 belongs to LED strip 1, etc.
#
# HOW IT WORKS (per sector + LED strip)
#   Distance -> which RANGE you are in (R and RF are the same, 3 steps of 50 cm):
#     further than 2.40 m ................ STANDBY
#     2.40 - 1.90 m ...................... R1 / RF1
#     1.90 - 1.40 m ...................... R2 / RF2
#     1.40 - 0.90 m (and closer) ......... R3 / RF3
#
#   Time -> how many pulses run through the strip per 3 seconds (the LEVEL):
#     0 - 2 s in a range ....... SB
#     2 - 4 s .................. A1
#     4 - 6 s .................. A2
#     longer than 6 s .......... A3   (number of pulses per level: see block 4)
#   The speed (how fast a pulse travels) is always the same. The pulses come in a
#   fixed rhythm, evenly spread over each 3-second window.
#   Enter a (different) range or a new level and a pulse leaves IMMEDIATELY,
#   even if another pulse is still running over the strip (direct feedback).
#   At least 1 LED is always on: the LED where the pulses start.
#   Switch to another R range and the time starts again at SB.
#   Walk away (outside the ranges) and the time counts back down just as fast:
#   A3 -> A2 -> A1 -> SB.
#
#   ^ Ranges, time and levels only apply to the PHOTONIC mode.
#
#   ELECTRONIC mode: no ranges and no levels, only DISTANCE.
#     The closer you are, the more pulses per second. This is recalculated every
#     frame, so every step you take shows up in the rhythm right away.
#     2.00 m -> 1 pulse per 2 s ... 0.80 m -> 5 pulses per second (adjustable in block 4c).
#     Nobody within 2 m -> calm standby rhythm. Step inside -> a pulse right away.
#     Colour = yellow.
#
#   Every pulse is always 6 LEDs long (both modes).
#   PHOTONIC mode:   each sector has 3 colours of its own (RF1 -> RF3), blending smoothly:
#                    sector 1 = violet -> blue -> mint
#                    sector 2 = bright green -> orange -> red
#
#   Press the button to switch between electronic and photonic.
#   The serial monitor shows per sector: distance, range, level and time,
#   plus the CLOSEST point all around (distance + angle). Use that to set up the
#   sectors: stand where LED strip 1 should react and read off the angle.

import math
import time

import board
import busio
import digitalio
import neopixel

# #####################################################################
#                 SETTINGS - FEEL FREE TO CHANGE THESE
# #####################################################################

# ---------------------------------------------------------------------
# 1. COLOURS  (red, green, blue) - each number from 0 to 255
# ---------------------------------------------------------------------
YELLOW = (255, 170, 0)      # the colour of the ELECTRONIC mode

# Colours you can use:
VIOLET = (150,   0, 255)
BLUE   = (  0,  60, 255)
MINT   = (  0, 255, 120)    # mint / light green (sector 1)
GREEN  = ( 60, 255,   0)    # bright grass green, a bit of red so it doesn't look minty (sector 2)
YELLOW_P = (255, 200,  0)   # yellow for the photonic mode (not used right now)
ORANGE = (255, 110,   0)    # a bit more green, so it is clearly different from red
RED    = (255,   0,   0)

# PHOTONIC mode: 3 colours per sector, from far (RF1) to close (RF3)
SECTOR_COLOURS = [
    [VIOLET, BLUE, MINT],       # sector 1 / LED strip 1
    [GREEN, ORANGE, RED],       # sector 2 / LED strip 2
]
COLOUR_LIGHTER = 0.3    # 0.0 - 1.0: how much lighter the colour gets halfway between two colours
                        # (0 = plain blend, 0.3 = purple -> lighter purple -> light blue -> blue)

# ---------------------------------------------------------------------
# 2. RANGES  (distance in millimetres: 1000 mm = 1 metre)
# ---------------------------------------------------------------------
START_DISTANCE = 2400   # further away than this = STANDBY. RF1 starts here.
STEP           = 500    # each step (RF) is 50 cm. 3 steps -> down to 0.90 m.
NUM_RF         = 3      # number of colour steps (must equal the number of colours per sector)

# Which RF steps belong to which R range. In the lofi prototype: 1 to 1.
R1_UPTO_RF = 1          # R1 = RF1   (2.40 - 1.90 m)
R2_UPTO_RF = 2          # R2 = RF2   (1.90 - 1.40 m)
                        # R3 = RF3   (1.40 - 0.90 m, and everything closer)

RANGE_MARGIN  = 50      # mm: only switch range once you are 5 cm past the border
RANGE_CONFIRM = 0.5     # seconds: how long you must stay in a new range before it counts
                        # (stops a single bad reading from resetting the time)

# ---------------------------------------------------------------------
# 3. TIME  (seconds in a range) - PHOTONIC mode only
# ---------------------------------------------------------------------
A1_AFTER = 2            # after 2 s -> A1
A2_AFTER = 4            # after 4 s -> A2
A3_AFTER = 6            # after 6 s -> A3
# Walk away and the time counts back down. A3 then stays on a little longer
# (as long as the step from A2 to A3) before it drops to A2.

# ---------------------------------------------------------------------
# 4. WHAT EACH LEVEL DOES: HOW MANY PULSES PER WINDOW  (PHOTONIC mode)
#    Per window of 3 seconds this many pulses are sent, in a fixed rhythm:
#    the first one right at the start, the rest evenly spread.
# ---------------------------------------------------------------------
PULSE_WINDOW = 3.0      # seconds: the length of a window

PULSES_SB = 1           # SB: 1 pulse  per 3 s
PULSES_A1 = 3           # A1: 3 pulses per 3 s
PULSES_A2 = 4           # A2: 4 pulses per 3 s
PULSES_A3 = 6           # A3: 6 pulses per 3 s

MIN_GAP     = 0.5       # seconds: minimum time between two pulses (otherwise they stick together)
PULSE_SPEED = 50        # LEDs per second: the speed, for all levels and both modes

# ---------------------------------------------------------------------
# 4b. PULSE LENGTH (in LEDs)
# ---------------------------------------------------------------------
PULSE_LENGTH = 6        # every pulse is always 6 LEDs long (both modes, all ranges)

# ---------------------------------------------------------------------
# 4c. ELECTRONIC MODE: PULSES BY DISTANCE (no ranges, no levels)
#     The closer, the more pulses per second. Smooth, no steps.
# ---------------------------------------------------------------------
E_FAR           = 2000  # mm: it starts reacting from here (slowest rhythm)
E_NEAR          = 800   # mm: the rhythm is fastest here (closer stays at maximum)
E_PULSES_FAR    = 0.5   # pulses per second at E_FAR    (0.5 = 1 pulse per 2 s)
E_PULSES_NEAR   = 5.0   # pulses per second at E_NEAR   (5 = 5 pulses per second)
E_PULSES_STANDBY = 0.33 # pulses per second when nobody is there (0.33 = 1 per 3 s)
E_INSTANT_PULSE = True  # True = a pulse right away as soon as someone steps within E_FAR
# Note: the maximum is limited automatically so there is always a gap
# between two pulses (depends on PULSE_SPEED and PULSE_LENGTH).

# ---------------------------------------------------------------------
# 5. MODE AT START-UP + BUTTON
# ---------------------------------------------------------------------
MODE = "electronic"     # "electronic" or "photonic"
BUTTON_PIN = board.A2   # button in Grove port A2 (None = no button)

# ---------------------------------------------------------------------
# 6. LED STRIPS AND LIDAR SECTORS
#    LED strip: (port, number of LEDs, which sector: 0 = sector 1, 1 = sector 2)
# ---------------------------------------------------------------------
STRANDS = [
    (board.D7, 144, 0),         # LED strip 1 belongs to sector 1
    (board.A0, 144, 1),         # LED strip 2 belongs to sector 2
]
# Sectors = pie slices of the LiDAR circle, in degrees (0 - 360, clockwise).
# (from, to). Crossing 0 is fine: (330, 30) = from 330 degrees via 0 to 30 degrees.
# Set them with the serial monitor: stand where you want and look at "closest ... degrees".
SECTORS = [
    (330, 30),                  # sector 1 -> LED strip 1  (60 degrees wide, around 0)
    (150, 210),                 # sector 2 -> LED strip 2  (60 degrees wide, around 180)
]

# ---------------------------------------------------------------------
# 7. WHAT THE PULSES LOOK LIKE
# ---------------------------------------------------------------------
BRIGHTNESS        = 0.3   # 0.0 - 1.0 overall brightness
REVERSE           = True  # True = pulses run from the end of the strip to the start
MAX_SIGNALS       = 30    # maximum number of pulses at the same time per strip
ALWAYS_ON         = True  # True = the LED where the pulses start is always lit
ALWAYS_ON_LEVEL   = 0.4   # 0.0 - 1.0: how bright that LED is (1.0 = as bright as a pulse)

# ---------------------------------------------------------------------
# 8. LIDAR TECHNICAL (usually leave as is)
# ---------------------------------------------------------------------
NO_READING     = 4000   # mm: anything further away counts as "nobody"
SMOOTHING      = 0.6    # 0.05 - 1.0: lower = calmer but slower (the LiDAR is steady, so higher is fine)
LIDAR_TX       = board.TX   # Grove UART0, white wire  -> RX of the LiDAR
LIDAR_RX       = board.RX   # Grove UART0, yellow wire <- TX of the LiDAR
LIDAR_MIN      = 150    # mm: ignore anything closer (the pole, the stand, your own cable)
LIDAR_POINTS   = 3      # only see something if at least this many points see it (filters dust/noise)
LIDAR_STRENGTH = 0      # 0 - 255: ignore points with a weaker echo (0 = use everything)
LIDAR_CHECK    = True   # True = throw away broken packets (set to False if 'bad' keeps rising)

# #####################################################################
#                END OF SETTINGS - THE CODE IS BELOW
# #####################################################################

PULSES_PER_LEVEL = (PULSES_SB, PULSES_A1, PULSES_A2, PULSES_A3)
for _colours in SECTOR_COLOURS:
    if len(_colours) != NUM_RF:
        raise ValueError("Each sector must have exactly NUM_RF colours in SECTOR_COLOURS")
LEVEL_NAMES = ("SB", "A1", "A2", "A3")
RANGE_NAMES = ("STANDBY", "R1", "R2", "R3")
TIME_MAX = A3_AFTER + (A3_AFTER - A2_AFTER)     # time counts up to here (A3 + margin)


def range_of(mm):
    """0 = standby, 1 = R1, 2 = R2, 3 = R3 - derived from the RF step."""
    rf = rf_of(mm)
    if rf == 0:
        return 0
    if rf <= R1_UPTO_RF:
        return 1
    if rf <= R2_UPTO_RF:
        return 2
    return 3


def range_with_margin(mm, current):
    """Range, but only switch once you are RANGE_MARGIN past the border."""
    new = range_of(mm)
    if new == current:
        return current
    if new > current:       # came closer
        return max(current, range_of(mm + RANGE_MARGIN))
    return min(current, range_of(mm - RANGE_MARGIN))   # moved further away


def spectrum_position(mm):
    """0.0 at START_DISTANCE, 1.0 one step closer, ... NUM_RF at the end."""
    return (START_DISTANCE - mm) / STEP


def rf_of(mm):
    """Which RF step (1 to NUM_RF), or 0 if you are further away than START_DISTANCE."""
    if mm > START_DISTANCE:
        return 0
    return max(1, min(NUM_RF, int(spectrum_position(mm)) + 1))


def spectrum_colour(mm, spectrum):
    """Smooth colour: in the middle of an RF step it is the pure colour,
    between two steps it blends (and gets slightly lighter halfway)."""
    x = spectrum_position(mm) - 0.5
    last = len(spectrum) - 1
    if x <= 0:
        return spectrum[0]
    if x >= last:
        return spectrum[last]
    i = int(x)
    t = x - i
    a, b = spectrum[i], spectrum[i + 1]
    white = COLOUR_LIGHTER * math.sin(math.pi * t)     # 0 at the edges, max halfway
    colour = []
    for k in range(3):
        c = a[k] + (b[k] - a[k]) * t
        c = c + (255 - c) * white
        colour.append(int(c))
    return tuple(colour)


# highest rhythm that still leaves at least 2 dark LEDs between two pulses
E_MAX_RATE = PULSE_SPEED / (PULSE_LENGTH + 2)


def e_pulses_per_second(mm):
    """Electronic mode: how many pulses per second at this distance.
    Every step closer makes the rhythm faster by the same percentage,
    so it feels equally clear everywhere (not only right at the end)."""
    t = (E_FAR - mm) / (E_FAR - E_NEAR)        # 0 = far, 1 = close
    t = max(0.0, min(1.0, t))
    rate = E_PULSES_FAR * (E_PULSES_NEAR / E_PULSES_FAR) ** t
    return min(rate, E_MAX_RATE)


def level_of(seconds):
    """0 = SB, 1 = A1, 2 = A2, 3 = A3."""
    if seconds >= A3_AFTER:
        return 3
    if seconds >= A2_AFTER:
        return 2
    if seconds >= A1_AFTER:
        return 1
    return 0


# ------------------------------- LiDAR --------------------------------------
def in_sector(angle, sector):
    start, end = sector
    if start <= end:
        return start <= angle <= end
    return angle >= start or angle <= end      # sector crosses 0


class Lidar:
    """YDLIDAR T-mini Plus over UART (230400 baud, 3.3 V).
    Reads whatever has arrived every frame, without waiting. Per revolution of the
    LiDAR (6-12 times per second) each sector gets a new distance."""

    def __init__(self, tx, rx, sectors):
        self.uart = busio.UART(tx, rx, baudrate=230400, timeout=0,
                               receiver_buffer_size=8192)
        self.sectors = sectors
        self.points = [[] for _ in sectors]    # distances in this revolution, per sector
        self.smoothed = [float(NO_READING)] * len(sectors)
        self.buf = bytearray()
        self.last_data = -10.0
        self.last_start = -10.0
        self.last_revolution = 0.0
        self.good = 0                          # good packets (for the serial monitor)
        self.bad = 0                           # broken packets
        self.revolutions = 0
        self.closest = NO_READING              # closest point all around (this revolution)
        self.closest_angle = 0.0
        self.show_closest = (NO_READING, 0.0)  # from the previous revolution, for printing
        self.start(time.monotonic())

    def start(self, now):
        """A5 60 = 'start spinning and measuring'. It does not start by itself."""
        self.uart.write(b"\xa5\x60")
        self.last_start = now

    def has_data(self, now):
        return now - self.last_data < 1.0

    def update(self, now):
        n = self.uart.in_waiting
        if n:
            self.buf.extend(self.uart.read(n))
            self.last_data = now
        elif now - self.last_data > 2.0 and now - self.last_start > 2.0:
            self.start(now)                    # no data? start again
            return

        buf = self.buf
        i = 0
        length = len(buf)
        while True:
            # find the start of a packet: AA 55
            while i + 1 < length and not (buf[i] == 0xAA and buf[i + 1] == 0x55):
                i += 1
            if i + 10 > length:
                break
            lsn = buf[i + 3]                   # number of samples in this packet
            if lsn == 0 or lsn > 100:          # nonsense -> search 1 byte further
                i += 1
                continue
            end = i + 10 + 3 * lsn
            if end > length:
                break                          # packet not complete yet
            if LIDAR_CHECK and not self.check(buf, i, lsn):
                self.bad += 1
                i += 1
                continue
            self.good += 1
            if buf[i + 2] & 1:
                self.revolution_done(now)      # start packet = new revolution
            else:
                self.process(buf, i, lsn)
            i = end
        if i:
            self.buf = buf[i:]
        if len(self.buf) > 4096:               # stuck? start over
            self.buf = bytearray()
        if now - self.last_revolution > 0.5:   # missed the start packet: finish anyway
            self.revolution_done(now)

    def check(self, b, i, lsn):
        """Check code: XOR of all 16-bit words except the check code itself."""
        cs = 0x55AA ^ (b[i + 2] | b[i + 3] << 8) ^ (b[i + 4] | b[i + 5] << 8) ^ (b[i + 6] | b[i + 7] << 8)
        j = i + 10
        for _ in range(lsn):
            cs ^= b[j] ^ (b[j + 1] | b[j + 2] << 8)
            j += 3
        return cs == (b[i + 8] | b[i + 9] << 8)

    def process(self, b, i, lsn):
        fsa = ((b[i + 4] | b[i + 5] << 8) >> 1) / 64.0     # angle of the first sample (degrees)
        lsa = ((b[i + 6] | b[i + 7] << 8) >> 1) / 64.0     # angle of the last sample
        diff = lsa - fsa
        if diff < 0:
            diff += 360.0
        step = diff / (lsn - 1) if lsn > 1 else 0.0
        j = i + 10
        for k in range(lsn):
            strength = b[j]
            mm = (b[j + 2] << 6) + (b[j + 1] >> 2)
            j += 3
            if mm < LIDAR_MIN or mm > NO_READING or strength < LIDAR_STRENGTH:
                continue
            angle = fsa + step * k
            if angle >= 360.0:
                angle -= 360.0
            if mm < self.closest:
                self.closest = mm
                self.closest_angle = angle
            for s, sector in enumerate(self.sectors):
                if in_sector(angle, sector):
                    self.points[s].append(mm)

    def revolution_done(self, now):
        """End of a revolution: work out the distance per sector and smooth it."""
        self.last_revolution = now
        self.revolutions += 1
        for s, values in enumerate(self.points):
            if len(values) >= LIDAR_POINTS:
                values.sort()
                raw = values[LIDAR_POINTS - 1]  # the n-th closest point (not 1 stray point)
            else:
                raw = NO_READING
            self.smoothed[s] += SMOOTHING * (raw - self.smoothed[s])
            self.points[s] = []
        self.show_closest = (self.closest, self.closest_angle)
        self.closest = NO_READING


# ------------------------------- LED strip ----------------------------------
class Signal:
    def __init__(self, color, length):
        self.color = color
        self.pos = 0.0                                      # starts at the beginning of the strip
        self.length = length                                # a band this many LEDs long


class Strand:
    """One LED strip with its own pulses, range, time and level."""

    def __init__(self, pixels, colours):
        self.pixels = pixels
        self.colours = colours          # the 3 photonic colours of this sector
        self.n = len(pixels)
        self.distance = float(NO_READING)
        self.signals = []

        self.range = 0                  # 0 = standby, 1-3 = R1-R3
        self.candidate = 0              # range we might be entering
        self.candidate_since = 0.0
        self.last_range = 1             # to notice when you switch range
        self.seconds = 0.0              # seconds in the range (counts down when you leave)
        self.level = 0                  # 0 = SB, 1 = A1, 2 = A2, 3 = A3

        self.schedule = []              # moments when the next pulses leave
        self.window_end = 0.0           # when the current window ends
        self.window_level = -1          # which level the schedule belongs to
        self.window_range = -1          # which range the schedule belongs to
        self.last_pulse = -100.0        # when the last scheduled pulse left

        self.phase = 0.0                # electronic: counts up to 1, then a pulse leaves
        self.rate = E_PULSES_STANDBY    # electronic: current pulses per second
        self.was_inside = False         # electronic: was someone there last frame?
        self.e_inside = False           # electronic: is someone within E_FAR?
        self.e_since = 0.0

        self.buf_r = [0.0] * self.n
        self.buf_g = [0.0] * self.n
        self.buf_b = [0.0] * self.n
        self.mark = bytearray(self.n)
        self.lit = []

    def colour(self):
        if mode == "electronic":
            return YELLOW
        return spectrum_colour(self.distance, self.colours)

    def pulse_length(self):
        return PULSE_LENGTH                     # always the same length

    def react_to(self, distance, now, dt):
        self.distance = distance
        # --- 1. which range are you in? (with a margin and a short confirmation time) ---
        proposal = range_with_margin(distance, self.range)
        if proposal == self.range:
            self.candidate = self.range
        elif proposal != self.candidate:
            self.candidate = proposal
            self.candidate_since = now
        elif now - self.candidate_since >= RANGE_CONFIRM:
            # the new range is confirmed
            if proposal != 0 and proposal != self.last_range:
                self.seconds = 0.0              # another range -> back to SB
            self.range = proposal
            if proposal != 0:
                self.last_range = proposal

        # --- 2. time: count up inside a range, count down in standby ---
        if self.range != 0:
            self.seconds = min(TIME_MAX, self.seconds + dt)
        else:
            self.seconds = max(0.0, self.seconds - dt)
        self.level = level_of(self.seconds)

    def spawn(self):
        if len(self.signals) >= MAX_SIGNALS:
            return
        self.signals.append(Signal(self.colour(), self.pulse_length()))

    def new_window(self, now, changed=False):
        """Schedule the pulses for the coming window in a fixed rhythm:
        the first one right away, the rest evenly spaced (window / number of pulses).
        changed=True: you just entered another range/level -> pulse RIGHT AWAY,
        even if another pulse is still running over the strip."""
        count = PULSES_PER_LEVEL[self.level]
        step = PULSE_WINDOW / count
        if changed:
            start = now
        else:
            start = max(now, self.last_pulse + MIN_GAP)   # not on top of the previous pulse
        self.schedule = [start + step * k for k in range(count)]
        self.window_end = start + PULSE_WINDOW
        self.window_level = self.level
        self.window_range = self.range

    def update_electronic(self, now, dt):
        """Rhythm straight from the distance. The 'phase' rises with the rhythm; at 1 a
        pulse leaves. When the distance changes, the rhythm changes right along."""
        # inside/outside E_FAR, with the same margin and confirmation as the ranges,
        # but separate from the photonic ranges (those start further away)
        d = self.distance
        want = d <= E_FAR + RANGE_MARGIN if self.e_inside else d < E_FAR - RANGE_MARGIN
        if want == self.e_inside:
            self.e_since = now
        elif now - self.e_since >= RANGE_CONFIRM:
            self.e_inside = want
        inside = self.e_inside
        if inside:
            self.rate = e_pulses_per_second(self.distance)
        else:
            self.rate = E_PULSES_STANDBY
        if E_INSTANT_PULSE and inside and not self.was_inside:
            self.phase = 1.0            # just stepped inside -> a pulse right away
        self.was_inside = inside

        self.phase += self.rate * dt
        if self.phase >= 1.0:
            self.phase = 0.0
            self.spawn()

    def update(self, now, dt):
        if mode == "electronic":
            self.update_electronic(now, dt)
            self.window_level = -1      # photonic will start with a fresh window later
            self.move(dt)
            return
        self.was_inside = False

        # new window when the window is over, or right away on another range/level
        changed = (self.level != self.window_level or self.range != self.window_range)
        if changed or now >= self.window_end:
            self.new_window(now, changed)

        # send the scheduled pulses
        while self.schedule and self.schedule[0] <= now:
            self.last_pulse = self.schedule.pop(0)
            self.spawn()

        self.move(dt)

    def move(self, dt):
        # move the pulses, and remove them when they reach the end
        step = PULSE_SPEED * dt
        for s in self.signals:
            s.pos += step
        self.signals = [s for s in self.signals if s.pos - s.length < self.n]

    def draw(self):
        """Only the LEDs that give light (now or just before) are calculated and written."""
        br, bg, bb = self.buf_r, self.buf_g, self.buf_b
        mark = self.mark
        lit = []

        def add(idx, v, color):
            if not mark[idx]:
                mark[idx] = 1
                lit.append(idx)
                br[idx] = 0.0
                bg[idx] = 0.0
                bb[idx] = 0.0
            br[idx] += v * color[0]
            bg[idx] += v * color[1]
            bb[idx] += v * color[2]

        # each pulse = a band of s.length LEDs, evenly bright, with soft edges
        # so it glides smoothly between the LEDs
        n = self.n
        for s in self.signals:
            head = s.pos
            first = math.floor(head)
            begin = head - s.length
            for idx in range(math.floor(begin), first + 2):
                if 0 <= idx < n:
                    v = min(idx, head) - max(idx - 1, begin)        # how much of this LED is covered
                    if v > 0.0:
                        add(idx, v, s.color)

        # always at least 1 LED on: the LED where the pulses start
        if ALWAYS_ON:
            add(0, ALWAYS_ON_LEVEL, self.colour())

        # only write the LEDs that changed
        px = self.pixels
        last = n - 1
        for i in self.lit:
            if not mark[i]:
                px[last - i if REVERSE else i] = (0, 0, 0)
        for i in lit:
            px[last - i if REVERSE else i] = (
                min(255, int(br[i])), min(255, int(bg[i])), min(255, int(bb[i])))
            mark[i] = 0
        self.lit = lit
        px.show()


# ------------------------------- Button -------------------------------------
mode = MODE

button = None
button_idle = False
if BUTTON_PIN is None:
    print("No button set (BUTTON_PIN = None)")
else:
    button = digitalio.DigitalInOut(BUTTON_PIN)
    button.switch_to_input()
    time.sleep(0.05)
    button_idle = button.value
    print("Button ready, value when not pressed:", button_idle)
button_was_pressed = False
button_last_change = 0.0


def check_button(now):
    """Switch mode on every press (0.2 s debounce)."""
    global mode, button_was_pressed, button_last_change
    if button is None:
        return
    pressed = button.value != button_idle
    if pressed != button_was_pressed and now - button_last_change > 0.2:
        button_was_pressed = pressed
        button_last_change = now
        if pressed:
            mode = "photonic" if mode == "electronic" else "electronic"
            print("Mode ->", mode)


# ------------------------------- Start --------------------------------------
if len(SECTOR_COLOURS) < len(SECTORS):
    raise ValueError("SECTOR_COLOURS has fewer colour lists than there are SECTORS")
lidar = Lidar(LIDAR_TX, LIDAR_RX, SECTORS)
print("LiDAR started (230400 baud). It will start spinning now.")

strands = []
for pin, count, sector_index in STRANDS:
    px = neopixel.NeoPixel(pin, count, brightness=BRIGHTNESS, auto_write=False)
    px.fill((0, 0, 0))
    px.show()
    strands.append((Strand(px, SECTOR_COLOURS[sector_index]), sector_index))

print("Mode:", mode)
print("Electronic: distance | inside/standby | pulses per second")
print("Photonic:   distance | range | colour step RF | level | time")
print("Below that: closest point all around (mm @ degrees) and LiDAR status")
last = time.monotonic()
last_print = last
while True:
    now = time.monotonic()
    frame_time = now - last
    dt = min(frame_time, 0.1)
    last = now

    check_button(now)

    # read the LiDAR (never waits, only takes what has already arrived)
    lidar.update(now)
    data_ok = lidar.has_data(now)
    distances = lidar.smoothed if data_ok else [NO_READING] * len(SECTORS)

    for strand, sector_index in strands:
        strand.react_to(distances[sector_index], now, dt)
        strand.update(now, dt)
        strand.draw()

    if now - last_print > 0.5:
        last_print = now
        parts = []
        for st, si in strands:
            dist = "{:4.0f} mm".format(distances[si]) if data_ok else "NO DATA"
            rf = rf_of(distances[si])
            rf_text = " RF{}".format(rf) if (mode == "photonic" and rf) else ""
            if mode == "electronic":
                parts.append("S{}: {} {:7} {:4.1f} pulses/s".format(
                    si + 1, dist, "inside" if st.e_inside else "STANDBY", st.rate))
            else:
                parts.append("S{}: {} {:7}{} {} {:4.1f}s".format(
                    si + 1, dist, RANGE_NAMES[st.range], rf_text, LEVEL_NAMES[st.level], st.seconds))
        fps = "{:.0f} fps".format(1 / frame_time) if frame_time > 0 else ""
        print("  |  ".join(parts) + "  |  " + fps + "  |  " + mode)
        d, h = lidar.show_closest
        if not data_ok:
            status = "!! no LiDAR data: check 5V, GND and TX->yellow / RX->white"
        else:
            status = "closest {:4.0f} mm @ {:5.1f} degrees   (revolutions {}, packets good {} / bad {})".format(
                d, h, lidar.revolutions, lidar.good, lidar.bad)
        print("    " + status)
