#!/usr/bin/env python3
"""Generates ControlGuide.png (user guide) from ControlBox.jpeg.

Usage:  python3 duplo/docs/make_guide.py
Needs Pillow and the DejaVu fonts. Edit the texts below and run it again.
"""
import os
from PIL import Image, ImageDraw, ImageFont, ImageOps

HERE = os.path.dirname(os.path.abspath(__file__))
FONT_DIR = "/usr/share/fonts/truetype/dejavu"

W = 1600
MARGIN = 60
GAP = 38
COL_W = (W - 2 * MARGIN - GAP) // 2

BG = (247, 243, 236)
RED = (214, 48, 49)
GREEN = (46, 160, 90)
PURPLE = (130, 78, 180)
BLUE = (31, 112, 200)
ORANGE = (232, 118, 34)
GREY = (88, 92, 108)
DARK = (60, 63, 76)
TEXT = (40, 40, 40)
NOTE = (110, 110, 110)
YELLOW = (245, 190, 30)
LED_OFF = (215, 215, 215)


def font(size, bold=False):
    name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
    return ImageFont.truetype(os.path.join(FONT_DIR, name), size)


F_TITLE = font(60, True)
F_SUB = font(34)
F_H = font(30, True)
F_BODY = font(25)
F_NOTE = font(22)
F_SMALL = font(21)
F_LABEL = font(22, True)


def wrap(draw, text, fnt, width):
    lines, line = [], ""
    for word in text.split(" "):
        test = (line + " " + word).strip()
        if draw.textlength(test, font=fnt) <= width:
            line = test
        else:
            lines.append(line)
            line = word
    lines.append(line)
    return lines


# ---------------------------------------------------------------------------
# Texts. Item kinds: ("b", text) bullet, ("t", text) indented text,
# ("n", text) note, ("sw", [(color, label), ...]) colour swatches
# ---------------------------------------------------------------------------

CARDS = [
    (GREEN, "1", "Start a train", [
        ("b", "Switch the Duplo train on (button on the train)."),
        ("b", "Choose a free number with ENABLE 1 / ENABLE 2. A free number flashes "
              "short (see \"What the LEDs mean\")."),
        ("b", "Press DRIVE: the LEDs flicker fast while searching (up to 15 seconds)."),
        ("b", "LEDs stay on: the train is connected. Its light blinks 3 times."),
        ("n", "LEDs flash short again: no train found. Check that the train is on "
              "and press DRIVE again."),
    ]),
    (PURPLE, "2", "Choose a train", [
        ("b", "ENABLE 2 = next, ENABLE 1 = back:"),
        ("t", "train 1 > 2 > 3 > 4 > together > train 1 ..."),
        ("b", "The light of the chosen train blinks 3 times, so you see which one it is."),
        ("b", "The SPEED knob does nothing until you press DRIVE once. So the train "
              "does not suddenly change its speed. This first press does not stop "
              "the train."),
        ("b", "All other trains keep going as they were."),
    ]),
    (BLUE, "3", "Drive", [
        ("b", "Turn SPEED to the right (more than 2 on the scale)."),
        ("b", "DRIVE short press: drive forward."),
        ("b", "DRIVE hold for 2 seconds: drive backward."),
        ("b", "To stop: press DRIVE again, or turn SPEED fully left for 2 seconds."),
        ("b", "To change direction: stop first, then press DRIVE short or long."),
        ("n", "On a green tile, or if the train is blocked, it stops by itself. "
              "Press DRIVE to continue."),
    ]),
    (ORANGE, "4", "Light and sound", [
        ("b", "LIGHT knob: choose a colour, then press COLOUR to light the train in it."),
        ("b", "SOUND knob picks the sound, HORN plays it. Knob from min to max:"),
        ("t", "Horn > Brake > Departure > Water refill > Steam"),
        ("b", "A green tile on the track stops the train and it honks:"),
        ("sw", [((46, 160, 90), "stop + horn")]),
    ]),
    (RED, "5", "Two trains together", [
        ("b", "Connect train 1 and train 2 and couple them back to back."),
        ("b", "Choose \"together\" (after train 4). It only appears when train 1 and 2 "
              "are connected."),
        ("b", "Both train lights blink yellow: the trains are waiting."),
        ("b", "DRIVE short: train 1 pulls. DRIVE hold: train 2 pulls. DRIVE again: "
              "stop. Front light white, back light red."),
        ("b", "SPEED knob: speed of the pulling train."),
        ("b", "LIGHT knob: speed of the other train (right = same speed). Set it a bit "
              "lower, so it is pulled and never pushes."),
        ("b", "If one train is blocked, both stop. HORN plays on both trains."),
        ("b", "To leave: press ENABLE 1 or ENABLE 2."),
    ]),
    (GREY, "6", "Switch a train off", [
        ("b", "Choose the train and hold HORN for 3 seconds."),
        ("b", "The train switches off, its number is free again."),
        ("n", "To use it again: switch the train on and press DRIVE (step 1)."),
    ]),
]

# Labels on the photo: (text, x, y, anchor, colour) in crop coordinates
# (crop of the photo: x 0..3024, y 780..3600, scaled by 1/4)
PHOTO_CROP = (0, 780, 3024, 3600)
PHOTO_LABELS = [
    ("SPEED", 218, 215, "l", (236, 236, 236)),
    ("LIGHT", 202, 420, "l", (236, 236, 236)),
    ("SOUND", 280, 645, "m", (236, 236, 236)),
    ("ENABLE 1", 285, 30, "m", (250, 205, 60)),
    ("ENABLE 2", 465, 30, "m", (250, 175, 50)),
    ("DRIVE", 545, 225, "r", (70, 140, 240)),
    ("COLOUR", 572, 415, "r", (60, 200, 100)),
    ("HORN", 500, 612, "m", (240, 240, 250)),
]

CONTROLS = [
    ("SPEED", "left: stop - right: fast"),
    ("LIGHT", "choose the train light colour"),
    ("SOUND", "choose the sound"),
    ("ENABLE 1", "back to the previous train"),
    ("ENABLE 2", "next train"),
    ("DRIVE", "short: forward - hold 2 s: backward - again: stop"),
    ("COLOUR", "light the train in the LIGHT colour"),
    ("HORN", "play the sound - hold 3 s: train off"),
]


# ---------------------------------------------------------------------------
# Drawing
# ---------------------------------------------------------------------------

def card_items_height(d, items, width):
    h = 0
    for kind, val in items:
        if kind == "sw":
            h += 60
        else:
            fnt = F_NOTE if kind == "n" else F_BODY
            h += len(wrap(d, val, fnt, width)) * (fnt.size + 11) + 8
    return h


def draw_card(img, d, x, y, w, h, color, num, title, items):
    d.rounded_rectangle((x + 4, y + 6, x + w + 4, y + h + 6), 22, fill=(225, 220, 210))
    d.rounded_rectangle((x, y, x + w, y + h), 22, fill=(255, 255, 255))
    d.rounded_rectangle((x, y, x + w, y + 70), 22, fill=color)
    d.rectangle((x, y + 40, x + w, y + 70), fill=color)
    d.ellipse((x + 18, y + 12, x + 64, y + 58), fill=(255, 255, 255))
    d.text((x + 41, y + 35), num, font=F_H, fill=color, anchor="mm")
    d.text((x + 80, y + 35), title, font=F_H, fill=(255, 255, 255), anchor="lm")

    tx = x + 56
    tw = w - 56 - 26
    cy = y + 92
    for kind, val in items:
        if kind == "sw":
            sx = tx
            for col, label in val:
                d.rounded_rectangle((sx, cy + 4, sx + 44, cy + 48), 7, fill=col, outline=(180, 180, 180))
                d.text((sx + 56, cy + 26), label, font=F_BODY, fill=TEXT, anchor="lm")
                sx += 56 + d.textlength(label, font=F_BODY) + 40
            cy += 60
            continue
        fnt = F_NOTE if kind == "n" else F_BODY
        col = NOTE if kind == "n" else TEXT
        lines = wrap(d, val, fnt, tw)
        if kind == "b":
            d.ellipse((x + 28, cy + 9, x + 40, cy + 21), fill=color)
        elif kind == "n":
            d.text((x + 34, cy), "!", font=font(24, True), fill=color, anchor="mt")
        for ln in lines:
            d.text((tx, cy), ln, font=fnt, fill=col)
            cy += fnt.size + 11
        cy += 8


def draw_dots(d, x, y, pattern, on_color):
    for i, on in enumerate(pattern):
        cx = x + i * 26
        d.ellipse((cx, y, cx + 18, y + 18), fill=on_color if on else LED_OFF)


def led_card_height():
    return 92 + 5 * 64 + 50 + 3 * 36 + 50 + 2 * 36 + 40


def draw_led_card(d, x, y, w):
    h = led_card_height()
    d.rounded_rectangle((x + 4, y + 6, x + w + 4, y + h + 6), 22, fill=(225, 220, 210))
    d.rounded_rectangle((x, y, x + w, y + h), 22, fill=(255, 255, 255))
    d.text((x + 28, y + 24), "What the LEDs mean", font=F_H, fill=DARK)
    cy = y + 80
    d.text((x + 28, cy), "Which train  (LED 1 in ENABLE 1, LED 2 in ENABLE 2)", font=F_SMALL, fill=NOTE)
    cy += 40
    on, off = 1, 0
    rows = [
        ("train 1", [on] * 6, [off] * 6),
        ("train 2", [off] * 6, [on] * 6),
        ("train 3", [on] * 6, [on] * 6),
        ("train 4", [on, on, off, off, on, on], [off, off, on, on, off, off]),
        ("together", [on, on, off, off, on, on], [on, on, off, off, on, on]),
    ]
    for label, l1, l2 in rows:
        d.text((x + 28, cy + 4), "LED 1", font=F_SMALL, fill=NOTE)
        d.text((x + 28, cy + 31), "LED 2", font=F_SMALL, fill=NOTE)
        draw_dots(d, x + 110, cy + 6, l1, YELLOW)
        draw_dots(d, x + 110, cy + 33, l2, YELLOW)
        d.text((x + 290, cy + 29), label, font=F_BODY, fill=TEXT, anchor="lm")
        cy += 64
    cy += 6
    d.text((x + 28, cy), "Is the train there?", font=F_SMALL, fill=NOTE)
    cy += 40
    for pat, label in [
        ([on] * 6, "on - connected"),
        ([on, off, on, off, on, off], "fast flicker - searching"),
        ([on, off, off, off, off, off], "short flash - free number"),
    ]:
        draw_dots(d, x + 110, cy, pat, YELLOW)
        d.text((x + 290, cy + 9), label, font=F_BODY, fill=TEXT, anchor="lm")
        cy += 36
    cy += 14
    d.text((x + 28, cy), "Main LED  (in COLOUR)", font=F_SMALL, fill=NOTE)
    cy += 40
    for pat, label in [
        ([on] * 6, "on - control is ready"),
        ([on, on, off, off, on, on], "slow blink - trains drive together"),
    ]:
        draw_dots(d, x + 110, cy, pat, GREEN)
        d.text((x + 290, cy + 9), label, font=F_BODY, fill=TEXT, anchor="lm")
        cy += 36
    return h


def draw_bricks(d, x, y):
    for i, col in enumerate([(245, 190, 30), (31, 112, 200), (46, 160, 90)]):
        bx = x + i * 92
        d.rounded_rectangle((bx, y + 18, bx + 78, y + 70), 8, fill=col)
        d.rounded_rectangle((bx + 8, y + 4, bx + 32, y + 24), 8, fill=col)
        d.rounded_rectangle((bx + 46, y + 4, bx + 70, y + 24), 8, fill=col)


def draw_photo_card(img, d, y):
    photo = ImageOps.exif_transpose(Image.open(os.path.join(HERE, "ControlBox.jpeg")))
    crop = photo.crop(PHOTO_CROP).resize((756, 705), Image.LANCZOS)
    pd = ImageDraw.Draw(crop)
    for text, lx, ly, anchor, col in PHOTO_LABELS:
        tw = pd.textlength(text, font=F_LABEL)
        if anchor == "l":
            x0 = lx
        elif anchor == "r":
            x0 = lx - tw - 24
        else:
            x0 = lx - (tw + 24) / 2
        pd.rounded_rectangle((x0, ly - 18, x0 + tw + 24, ly + 18), 18, fill=col, outline=(30, 30, 30), width=2)
        pd.text((x0 + 12, ly), text, font=F_LABEL, fill=(25, 25, 25), anchor="lm")
    mask = Image.new("L", crop.size, 0)
    ImageDraw.Draw(mask).rounded_rectangle((0, 0, crop.size[0], crop.size[1]), 18, fill=255)

    h = 70 + crop.size[1] + 40
    d.rounded_rectangle((MARGIN, y, W - MARGIN, y + h), 26, fill=DARK)
    d.text((MARGIN + 30, y + 22), "The controls", font=F_H, fill=(255, 255, 255))
    img.paste(crop, (MARGIN + 30, y + 70), mask)

    lx = MARGIN + 30 + crop.size[0] + 40
    ly = y + 90
    for name, desc in CONTROLS:
        d.text((lx, ly), name, font=font(26, True), fill=(255, 255, 255))
        d.text((lx, ly + 34), desc, font=F_SMALL, fill=(200, 200, 210))
        ly += 80
    return h


def main():
    img = Image.new("RGB", (W, 6000), BG)
    d = ImageDraw.Draw(img)

    # header
    d.rectangle((0, 0, W, 130), fill=RED)
    d.text((MARGIN, 65), "DuploControl", font=F_TITLE, fill=(255, 255, 255), anchor="lm")
    tx = MARGIN + d.textlength("DuploControl", font=F_TITLE) + 30
    d.text((tx, 70), "How to use the train control", font=F_SUB, fill=(255, 255, 255), anchor="lm")
    draw_bricks(d, W - MARGIN - 262, 26)

    y = 170
    y += draw_photo_card(img, d, y) + GAP

    # cards in two columns, row height = taller card
    xs = (MARGIN, MARGIN + COL_W + GAP)
    tw = COL_W - 56 - 26
    heights = [92 + card_items_height(d, c[3], tw) + 20 for c in CARDS]
    for row in range(2):
        hl, hr = heights[2 * row], heights[2 * row + 1]
        rh = max(hl, hr)
        for col in range(2):
            c = CARDS[2 * row + col]
            draw_card(img, d, xs[col], y, COL_W, rh, *c)
        y += rh + GAP

    # last row: card 5 left, card 6 + LED legend right
    h5, h6 = heights[4], heights[5]
    hled = led_card_height()
    right = h6 + GAP + hled
    left = max(h5, right)
    draw_card(img, d, xs[0], y, COL_W, left, *CARDS[4])
    draw_card(img, d, xs[1], y, COL_W, h6, *CARDS[5])
    draw_led_card(d, xs[1], y + h6 + GAP, COL_W)
    y += left + 50

    d.text((W // 2, y), "Have fun!", font=font(34, True), fill=RED, anchor="mm")
    y += 50

    img = img.crop((0, 0, W, y))
    out = os.path.join(HERE, "ControlGuide.png")
    img.save(out, optimize=True)
    print("wrote", out, img.size)


if __name__ == "__main__":
    main()
