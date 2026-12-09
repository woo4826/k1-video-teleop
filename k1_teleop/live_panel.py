"""Show the iPad camera, applied K1 motion and connection logs on Ubuntu."""

import argparse
from collections import deque
from io import BytesIO
from ipaddress import IPv4Address
import json
from pathlib import Path
import socket
from threading import Event, Thread
import time
import tkinter as tk

import mujoco
from PIL import Image, ImageTk

from .k1_sim import ARM_NAMES, fixed_arm_model


class CameraFeed:
    def __init__(self, peer, port):
        self.peer = str(peer)
        self.port = port
        self.latest = None
        self.error = None
        self.stop = Event()

    def receive(self):
        try:
            with socket.socket() as listener:
                listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                listener.bind(("0.0.0.0", self.port))
                listener.listen(1)
                listener.settimeout(0.3)
                while not self.stop.is_set():
                    try:
                        connection, address = listener.accept()
                    except TimeoutError:
                        continue
                    with connection:
                        if address[0] != self.peer:
                            continue
                        connection.settimeout(1.5)
                        try:
                            with connection.makefile("rb") as stream:
                                while not self.stop.is_set():
                                    count = int.from_bytes(stream.read(4), "big")
                                    if not 1 <= count <= 196_608:
                                        break
                                    jpeg = stream.read(count)
                                    if len(jpeg) != count:
                                        break
                                    self.latest = (time.monotonic_ns(), jpeg)
                        except (TimeoutError, OSError):
                            continue
        except OSError as exc:
            self.error = str(exc)


class TraceTail:
    def __init__(self, path):
        self.stream = path.open()

    def drain(self):
        while True:
            position = self.stream.tell()
            line = self.stream.readline()
            if not line.endswith("\n"):
                self.stream.seek(position)
                return
            yield json.loads(line)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--peer", type=IPv4Address, required=True)
    parser.add_argument("--port", type=int, default=8211)
    args = parser.parse_args()
    model = fixed_arm_model(args.model)
    data = mujoco.MjData(model)
    robot_camera = mujoco.MjvCamera()
    robot_camera.lookat[:] = model.stat.center
    robot_camera.lookat[2] += model.stat.extent * 0.12
    robot_camera.distance = model.stat.extent * 1.35
    robot_camera.azimuth, robot_camera.elevation = 155, -8
    addresses = [model.jnt_qposadr[model.joint(name).id] for name in ARM_NAMES]
    mujoco.mj_forward(model, data)
    renderer = mujoco.Renderer(model, width=610, height=410)

    root = tk.Tk()
    root.title("K1 Live · iPad + MuJoCo")
    root.configure(background="#141922")
    root.geometry("1320x720")
    root.minsize(960, 620)
    root.rowconfigure(1, weight=1)
    root.columnconfigure(0, weight=1)
    root.columnconfigure(1, weight=1)
    background, foreground = "#141922", "#e5edf7"
    for column, title in enumerate(("iPad · 2D ring / 3D dot / estimated diamond", "ROBOTIS K1 · fixed base")):
        tk.Label(root, text=title, bg=background, fg=foreground, font=("sans", 16, "bold")).grid(
            row=0, column=column, sticky="w", padx=16, pady=(14, 6)
        )
    camera_label = tk.Label(root, text="Waiting for iPad video", bg="#222b36", fg=foreground)
    camera_label.grid(row=1, column=0, padx=(16, 6), pady=6, sticky="nsew")
    sim_label = tk.Label(root, bg="#222b36")
    sim_label.grid(row=1, column=1, padx=(6, 16), pady=6, sticky="nsew")
    status = tk.Label(root, bg=background, fg="#8fd9b6", anchor="w", font=("sans", 12))
    status.grid(row=2, columnspan=2, sticky="ew", padx=16, pady=5)
    logs = tk.Label(root, bg="#222b36", fg=foreground, anchor="nw", justify="left",
                    font=("monospace", 10), padx=10, pady=7, height=6)
    logs.grid(row=3, columnspan=2, sticky="ew", padx=16, pady=(0, 12))

    feed = CameraFeed(args.peer, args.port)
    Thread(target=feed.receive, daemon=True).start()
    packets, publications, simulation = (
        TraceTail(args.run / filename) for filename in ("recording.jsonl", "publish.jsonl", "sim.jsonl")
    )
    recent_events = deque(maxlen=6)
    recent_batches = deque()
    packet = None
    current_pose = None
    camera_ns = None
    was_camera_online = False
    last_sides = ()
    first_stamp_after_gate = 0
    session = None
    needs_render = True

    def refresh():
        nonlocal packet, current_pose, camera_ns, last_sides, session, needs_render, was_camera_online
        nonlocal first_stamp_after_gate
        now = time.monotonic_ns()
        for row in packets.drain():
            packet = row
        if packet is not None and session != packet["source_session"]:
            session = packet["source_session"]
            recent_events.appendleft(f"iPad session {session[:8]} connected")
        for row in publications.drain():
            event = row["event"]
            if event == "published":
                if first_stamp_after_gate is None:
                    first_stamp_after_gate = row["stamp_ns"]
                last_sides = tuple(row.get("active_sides", ("left", "right")))
            else:
                if event == "gate_closed":
                    first_stamp_after_gate = None
                recent_events.appendleft(f"ROS  {event}: {row.get('reason', '')}".rstrip(": "))
        for row in simulation.drain():
            if row["event"] == "applied":
                current_pose = row
                last_sides = tuple(row.get("active_sides", last_sides))
                recent_batches.append(row["monotonic_ns"])
                needs_render = True
            else:
                detail = row.get("reason", f"{row['idle_ms']:.0f} ms" if "idle_ms" in row else "")
                recent_events.appendleft(f"K1   {row['event']}: {detail}".rstrip(": "))
        while recent_batches and now - recent_batches[0] > 1_000_000_000:
            recent_batches.popleft()

        video = feed.latest
        if video is not None and video[0] != camera_ns:
            received_ns, encoded = video
            try:
                with Image.open(BytesIO(encoded)) as photo:
                    if photo.format == "JPEG" and photo.width <= 960 and photo.height <= 960:
                        photo.thumbnail((610, 410))
                        camera_label.image = ImageTk.PhotoImage(photo)
                        camera_label.configure(image=camera_label.image, text="")
                        camera_ns = received_ns
            except (OSError, ValueError):
                pass
        camera_online = camera_ns is not None and now - camera_ns < 1_200_000_000
        if camera_online != was_camera_online:
            message = "Video  connected" if camera_online else "Video  disconnected"
            recent_events.appendleft(message)
            print(message, flush=True)
            was_camera_online = camera_online
        if not camera_online:
            camera_label.configure(image="", text=feed.error or "Waiting for iPad video")
        if needs_render:
            if current_pose is not None:
                angles = current_pose["actuated_joint_rad"]
                data.qpos[addresses] = [angles[name] for name in ARM_NAMES]
                mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera=robot_camera)
            sim_label.image = ImageTk.PhotoImage(Image.fromarray(renderer.render()))
            sim_label.configure(image=sim_label.image)
            needs_render = False

        pose_online = packet is not None and now - packet["received_monotonic_ns"] < 500_000_000
        applying = (current_pose is not None
                    and first_stamp_after_gate is not None
                    and current_pose["stamp_ns"] >= first_stamp_after_gate
                    and now - current_pose["monotonic_ns"] < 250_000_000)
        tracked = sum(joint["tracked"] is True for joint in packet["joints"].values()) if pose_online else 0
        pose_status = "offline"
        if pose_online:
            image_mask = packet.get("image_mask")
            estimated = (packet.get("estimated_mask") or 0).bit_count()
            measured = tracked - estimated
            image = f"{image_mask.bit_count()}/6" if image_mask is not None else "—"
            pose_status = f"2D {image} · 3D {measured}/6 · est {estimated}/6 · #{packet['sequence']}"
            if packet["person_count"] > 1:
                pose_status = f"{packet['person_count']} people · #{packet['sequence']}"
        follower = ", ".join(last_sides) if applying else "hold"
        angles = {} if current_pose is None else current_pose.get("elbow_opening_deg", {})
        elbow_status = f"    |    Elbow L {angles['left']:.0f}° R {angles['right']:.0f}°" if angles else ""
        status.configure(text=(
            f"Video {'connected' if camera_online else 'waiting'}    |    "
            f"Pose {pose_status}    |    K1 {follower} · {len(recent_batches)} Hz{elbow_status}"
        ))
        logs.configure(text="\n".join(recent_events) or "Waiting for ROS and K1 events")
        root.after(95, refresh)

    try:
        refresh()
        root.mainloop()
    finally:
        feed.stop.set()
        for tail in (packets, publications, simulation):
            tail.stream.close()
        renderer.close()


if __name__ == "__main__":
    main()
