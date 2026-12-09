"""Render public, synthetic arm joints alongside the actuated K1 replay.

Generate the input with tests/generate_arm_recording.py and the matching replay
with python -m k1_teleop.k1_sim. The input is a joint fixture, not camera video.
"""
import argparse
import bisect
import json
from pathlib import Path
import subprocess

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from k1_teleop.k1_sim import ARM_NAMES, fixed_arm_model
from k1_teleop.pose_record import read_recording

FPS = 24
BODY_WIDTH, HEIGHT = 480, 384
WIDTH = BODY_WIDTH * 2
SIDES = (("left", "#78dbef"), ("right", "#ffb47b"))
PARTS = ("shoulder", "elbow", "wrist")


def annotate(robot, mask, frame, state, seconds, shoulder_origin):
    canvas = Image.new("RGB", (WIDTH, HEIGHT), "#101b27")
    canvas.paste(Image.fromarray(robot), (BODY_WIDTH, 0), Image.fromarray(mask))
    draw = ImageDraw.Draw(canvas)
    plain, small = ImageFont.load_default(size=16), ImageFont.load_default(size=13)
    draw.rectangle((0, 0, WIDTH, 37), fill="#111a24")
    draw.rectangle((0, HEIGHT - 31, WIDTH, HEIGHT), fill="#111a24")
    draw.line((BODY_WIDTH, 37, BODY_WIDTH, HEIGHT - 32), fill="#576778")
    draw.text((18, 10), "Synthetic input joints", fill="white", font=plain)
    draw.text((BODY_WIDTH + 18, 10), "Actuated K1 in MuJoCo", fill="white", font=plain)
    for column in range(48, BODY_WIDTH, 48):
        draw.line((column, 65, column, HEIGHT - 45), fill="#253242")
    for row in range(65, HEIGHT - 44, 46):
        draw.line((21, row, BODY_WIDTH - 21, row), fill="#253242")

    for side, color in SIDES:
        joints = [frame.joints[f"{side}_{part}"].position_m for part in PARTS]
        if any(joint is None for joint in joints):
            continue
        # Oblique projection of the original ARKit-space points.
        ox, oy, oz = shoulder_origin
        points = [(BODY_WIDTH / 2 - 380 * (x - ox) + 180 * (z - oz),
                   120 - 535 * (y - oy) + 170 * (z - oz)) for x, y, z in joints]
        draw.line(points, width=6, fill=color, joint="curve")
        for x, y in points:
            draw.ellipse((x - 5, y - 5, x + 5, y + 5), fill=color)
    if not frame.usable:
        draw.text((BODY_WIDTH / 2, HEIGHT / 2), "Tracking unavailable",
                  fill="#ffd2a9", font=plain, anchor="mm")

    draw.text((18, HEIGHT - 23), "Left", fill=SIDES[0][1], font=small)
    draw.text((63, HEIGHT - 23), "Right", fill=SIDES[1][1], font=small)
    draw.text((117, HEIGHT - 23), f"Input t = {seconds:05.2f} s", fill="#d2dee8", font=small)
    status = "Accepting arm targets" if state["accepted"] else "Holding prior arm targets"
    draw.text((BODY_WIDTH + 18, HEIGHT - 23), status, fill="#d2dee8", font=small)
    return canvas


def render(model_path, recording, replay, output, start, end):
    frames = list(read_recording(recording))
    rows = [json.loads(line) for line in replay.read_text().splitlines()]
    if not frames or len(frames) != len(rows) or any(
        frame.sequence != row["sequence"] for frame, row in zip(frames, rows)
    ):
        raise ValueError("The input and simulation trace must match frame by frame.")
    if any(not row["finite"] or row["joint_limit_violations"] for row in rows):
        raise ValueError("The replay contains an invalid simulated pose.")
    reference = next((frame for frame in frames if frame.usable), None)
    if reference is None:
        raise ValueError("The replay has no frame with two complete arms.")
    shoulder_origin = np.mean([reference.joints[f"{side}_shoulder"].position_m for side, _ in SIDES], axis=0)
    first_ns = frames[0].received_monotonic_ns
    times = [(frame.received_monotonic_ns - first_ns) / 1e9 for frame in frames]
    if not 0 <= start < end <= times[-1] + 1 / FPS:
        raise ValueError("The requested interval is outside the replay.")
    model = fixed_arm_model(model_path)
    model.vis.headlight.active = 1
    model.vis.headlight.ambient[:] = (.7, .7, .7)
    model.vis.headlight.diffuse[:] = (.85, .85, .85)
    data = mj.MjData(model)
    camera = mj.MjvCamera()
    camera.type = mj.mjtCamera.mjCAMERA_FREE
    camera.lookat[:] = [0, 0, .62]
    camera.distance, camera.azimuth, camera.elevation = 2.95, 141, -8
    jpos = [model.joint(name).qposadr.item() for name in ARM_NAMES]

    command = ["ffmpeg", "-v", "error", "-n", "-f", "rawvideo", "-pixel_format", "rgb24",
               "-video_size", f"{WIDTH}x{HEIGHT}", "-framerate", str(FPS), "-i", "-",
               "-c:v", "libx264", "-crf", "19", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(output)]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder, mj.Renderer(
        model, height=HEIGHT, width=BODY_WIDTH
    ) as renderer:
        with encoder.stdin:
            for i in range(round((end - start) * FPS)):
                capture_time = start + i / FPS
                index = bisect.bisect_right(times, capture_time) - 1
                frame, row = frames[index], rows[index]
                data.qpos[jpos] = [row["actuated_joint_rad"][name] for name in ARM_NAMES]
                mj.mj_forward(model, data)
                renderer.update_scene(data, camera=camera)
                robot = renderer.render().copy()
                renderer.enable_segmentation_rendering()
                labels = renderer.render()
                mask = np.uint8((labels[:, :, 0] >= 0) & (labels[:, :, 1] == mj.mjtObj.mjOBJ_GEOM)) * 255
                renderer.disable_segmentation_rendering()
                encoder.stdin.write(annotate(robot, mask, frame, row, times[index], shoulder_origin).tobytes())
        if encoder.wait():
            raise RuntimeError("FFmpeg failed while encoding the replay.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("model", "recording", "replay", "output"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--start", type=float, required=True)
    parser.add_argument("--end", type=float, required=True)
    args = parser.parse_args()
    render(args.model, args.recording, args.replay, args.output, args.start, args.end)
