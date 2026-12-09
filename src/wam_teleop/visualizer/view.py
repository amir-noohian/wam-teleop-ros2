#!/usr/bin/env python3
"""Serve a saved WAM episode in a local browser."""

import argparse
from bisect import bisect_right
import csv
from functools import partial
import gzip
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import re


HERE = Path(__file__).resolve().parent
EPISODES = HERE.parent / "episodes"
MAX_FRAME_AGE_NS = 20_000_000


def number(value):
    if value is None or value == "":
        return None
    result = float(value)
    return result if math.isfinite(result) else None


class Episode:
    def __init__(self, directory):
        self.directory = directory
        metadata = json.loads((directory / "metadata.json").read_text())
        arm_time = {"leader": [], "follower": []}
        state = {}
        for arm, filename in (("leader", "leader.csv"), ("follower", "state.csv")):
            columns = [f"{arm}_{group}_{joint}" for group in ("jp", "jv") for joint in range(1, 8)]
            if arm == "follower":
                columns += ["gripper_command", "gripper_position", "gripper_feedback_valid", "gripper_fault"]
            state.update({column: [] for column in columns})
            with (directory / filename).open(newline="") as source:
                for row in csv.DictReader(source):
                    arm_time[arm].append(int(row["receive_t_ns"]))
                    for column in columns:
                        value = row[column]
                        if column == "gripper_feedback_valid":
                            state[column].append(value in ("True", "true", "1"))
                        else:
                            state[column].append(number(value))

        frame_time = []
        self.images = []
        index_file = directory / "frames.csv"
        if index_file.is_file():
            with index_file.open(newline="") as source:
                for row in csv.DictReader(source):
                    frame_time.append(int(row["receive_t_ns"]))
                    image = (directory / row["image"]).resolve()
                    image.relative_to(directory)
                    self.images.append(image)
        if not any(arm_time.values()):
            raise ValueError("episode needs at least one state sample")

        follower_time = arm_time["follower"]
        matches = []
        for stamp in frame_time:
            index = bisect_right(follower_time, stamp) - 1
            if index < 0 or stamp - follower_time[index] > MAX_FRAME_AGE_NS:
                matches.append(None)
            else:
                matches.append([index, (stamp - follower_time[index]) / 1e6])
        last_stamp = max((stamps[-1] for stamps in (*arm_time.values(), frame_time) if stamps), default=0)

        self.payload = json.dumps({
            "name": directory.name,
            "task": metadata.get("task", directory.name),
            "duration": max(last_stamp, 1) / 1e9,
            "armTime": {arm: [stamp / 1e9 for stamp in stamps] for arm, stamps in arm_time.items()},
            "frameTime": [stamp / 1e9 for stamp in frame_time],
            "state": state,
            "matches": matches,
            "maxSkew": max((match[1] for match in matches if match is not None), default=None),
            "matchedCount": sum(match is not None for match in matches),
        }, separators=(",", ":"), allow_nan=False).encode()
        self.compressed = gzip.compress(self.payload, compresslevel=4)

    def preview(self, index):
        return self.images[index].read_bytes()


class ViewerHandler(BaseHTTPRequestHandler):
    def __init__(self, *args, episode, **kwargs):
        self.episode = episode
        super().__init__(*args, **kwargs)

    def do_GET(self):
        if self.path == "/":
            self.reply("text/html; charset=utf-8", (HERE / "index.html").read_bytes())
        elif self.path == "/viewer.js":
            self.reply("text/javascript; charset=utf-8", (HERE / "viewer.js").read_bytes())
        elif self.path == "/episode.json":
            accepts_gzip = "gzip" in self.headers.get("Accept-Encoding", "")
            if accepts_gzip:
                self.reply("application/json", self.episode.compressed, encoding="gzip")
            else:
                self.reply("application/json", self.episode.payload)
        else:
            frame = re.fullmatch(r"/frame/(\d{1,10})\.jpg", self.path)
            if not frame:
                self.send_error(404)
                return
            try:
                image = self.episode.preview(int(frame[1]))
            except (IndexError, OSError):
                self.send_error(404, "Frame unavailable")
                return
            self.reply("image/jpeg", image)

    def reply(self, media_type, content, encoding=None):
        try:
            self.send_response(200)
            self.send_header("Content-Type", media_type)
            self.send_header("Content-Length", str(len(content)))
            self.send_header("Cache-Control", "no-store")
            if encoding:
                self.send_header("Content-Encoding", encoding)
            self.end_headers()
            self.wfile.write(content)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_request(self, code="-", size="-"):
        if code != 200:
            super().log_request(code, size)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", nargs="?", type=Path, help="saved episode directory (default: latest saved episode)")
    parser.add_argument("--port", type=int, default=8766)
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")

    if args.episode is None:
        candidates = [
            path for path in EPISODES.glob("episode_*")
            if not path.name.endswith(".partial") and (path / "metadata.json").is_file()
        ]
        if not candidates:
            parser.error(f"no saved episodes in {EPISODES}")
        args.episode = max(candidates, key=lambda path: path.name)

    try:
        episode = Episode(args.episode.resolve())
        handler = partial(ViewerHandler, episode=episode)
        with ThreadingHTTPServer(("127.0.0.1", args.port), handler) as server:
            print(f"Viewing {episode.directory.name} at http://127.0.0.1:{args.port}", flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    except (OSError, ValueError, KeyError) as error:
        parser.exit(1, f"Could not open the episode viewer: {error}\n")


if __name__ == "__main__":
    main()
