"""Draw the race state and numbers as one picture, so a dashboard can show them large."""

from io import BytesIO

from PIL import Image, ImageDraw, ImageFont

SIZE = (1600, 130)
BACKGROUND, LABEL, VALUE = (20, 22, 28), (150, 156, 168), (255, 255, 255)
GOOD, BAD, BUSY = (60, 200, 110), (255, 95, 85), (255, 200, 60)
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"


def font(size):
    """Return the bold font, or Pillow's own if it is not installed."""
    try:
        return ImageFont.truetype(FONT, size)
    except OSError:
        return ImageFont.load_default()


def fit(draw, text, size, width):
    """Return the largest font up to `size` that draws the text within `width` pixels."""
    while size > 16 and draw.textlength(text, font=font(size)) > width:
        size -= 2
    return font(size)


def state_colour(state):
    """Return red for a stop or a failure, green when finished, amber otherwise."""
    if state.startswith("STOPPED") or state in ("TIME LIMIT", "DID NOT DOCK"):
        return BAD
    return GOOD if state.endswith("FINISHED") or state == "RACE DAY OVER" else BUSY


def cells(state, values, gates, extra=()):
    """Return what to show: (label, text, colour, width share) from left to right.

    extra adds (label, text, good) cells at the end: good is True, False or None (neutral).
    A race without gates (the sprint) shows no gate cells.
    """
    missed, touched = int(values["missed"]), int(values["touched"])
    row = [
        ("STATE", state, state_colour(state), 5),
        ("TIME", f"{values['elapsed']:.1f} s", VALUE, 3),
        ("SPEED", f"{values['speed_kn']:.1f} kn", VALUE, 3),
        ("NEXT GATE" if gates else "TO GO", f"{values['next_gate_m']:.0f} m", VALUE, 2.4),
    ]
    if gates:
        row += [
            ("GATES", f"{int(values['passed'])} / {gates}", VALUE, 2.4),
            ("MISSED", str(missed), BAD if missed else GOOD, 1.8),
        ]
    row.append(("TOUCHED", str(touched), BAD if touched else GOOD, 2.1))
    for label, text, good in extra:
        row.append((label, text, VALUE if good is None else GOOD if good else BAD, 2.4))
    return row


def draw_scoreboard(state, values, gates, extra=()):
    """Return the scoreboard as JPEG bytes."""
    image = Image.new("RGB", SIZE, BACKGROUND)
    draw = ImageDraw.Draw(image)
    row = cells(state, values, gates, extra)
    unit = SIZE[0] / sum(c[3] for c in row)
    x = 0.0
    for label, text, colour, share in row:
        width = share * unit
        draw.text((x + 18, 12), label, font=font(22), fill=LABEL)
        big = fit(draw, text, 52, width - 30)
        draw.text((x + 18, 82), text, font=big, fill=colour, anchor="lm")
        x += width
        if x < SIZE[0] - 1:
            draw.line([(x, 14), (x, SIZE[1] - 14)], fill=(60, 64, 74), width=2)
    out = BytesIO()
    image.save(out, format="JPEG", quality=85)
    return out.getvalue()


SUMMARY_COLUMNS = (("RACE", 3), ("STATE", 5), ("TIME", 2.2), ("GATES", 2), ("TOUCHED", 2), ("", 4))
SUMMARY_ROW = 74


def draw_summary(title, rows):
    """Return the race day's table as JPEG bytes.

    rows are (race, state, time text, gates text, touched count, note); the note is the
    race's own figure, such as the berth error.
    """
    width = SIZE[0]
    image = Image.new("RGB", (width, 70 + SUMMARY_ROW * (len(rows) + 1)), BACKGROUND)
    draw = ImageDraw.Draw(image)
    draw.text((18, 35), title, font=fit(draw, title, 40, width - 36), fill=VALUE, anchor="lm")
    unit = width / sum(share for _, share in SUMMARY_COLUMNS)
    y = 70
    x = 0.0
    for label, share in SUMMARY_COLUMNS:
        draw.text((x + 18, y + 40), label, font=font(22), fill=LABEL, anchor="lm")
        x += share * unit
    for race, state, time, gates, touched, note in rows:
        y += SUMMARY_ROW
        draw.line([(0, y), (width, y)], fill=(60, 64, 74), width=2)
        texts = [
            (race, VALUE),
            (state, state_colour(state)),
            (time, VALUE),
            (gates, VALUE),
            (str(touched), BAD if touched else GOOD),
            (note, LABEL),
        ]
        x = 0.0
        for (text, colour), (_, share) in zip(texts, SUMMARY_COLUMNS, strict=True):
            cell = share * unit
            draw.text(
                (x + 18, y + 38),
                text,
                font=fit(draw, text, 36, cell - 30),
                fill=colour,
                anchor="lm",
            )
            x += cell
    out = BytesIO()
    image.save(out, format="JPEG", quality=85)
    return out.getvalue()
