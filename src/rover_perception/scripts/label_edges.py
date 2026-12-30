# Manual labelling of the true track edges on 40 video frames (ground truth for evaluate.py).
# Usage: python3 label_edges.py video.mp4
import json
import os
import sys
import cv2
import numpy as np

if len(sys.argv) < 2:
    sys.exit("usage: label_edges.py video.mp4")
video_path = sys.argv[1]
video_name = os.path.splitext(os.path.basename(video_path))[0]
labels_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), video_name + "_ground_truth.json")
FRAME_COUNT, SCALE = 40, 2

video = cv2.VideoCapture(video_path)
frames = []
while True:
    ok, frame = video.read()
    if not ok:
        break
    frames.append(frame)
if not frames:
    sys.exit("cannot open " + video_path)
numbers = [int(n) for n in np.linspace(0, len(frames) - 1, FRAME_COUNT)]
labels = json.load(open(labels_path)) if os.path.exists(labels_path) else {}
current = next((j for j, n in enumerate(numbers) if str(n) not in labels), 0)
history = []


def on_mouse(event, x, y, flags, _):
    side = {cv2.EVENT_LBUTTONDOWN: "left", cv2.EVENT_RBUTTONDOWN: "right"}.get(event)
    if side:
        frame_labels = labels.setdefault(str(numbers[current]), {"left": [], "right": []})
        frame_labels[side].append([x / SCALE, y / SCALE])
        history.append((str(numbers[current]), side))


cv2.namedWindow("labels", cv2.WINDOW_AUTOSIZE | cv2.WINDOW_GUI_NORMAL)
cv2.setMouseCallback("labels", on_mouse)
while True:
    canvas = cv2.resize(frames[numbers[current]], None, fx=SCALE, fy=SCALE)
    frame_labels = labels.get(str(numbers[current]), {"left": [], "right": []})
    for side, colour in (("left", (0, 255, 255)), ("right", (255, 0, 255))):
        points = np.array([[x * SCALE, y * SCALE] for x, y in frame_labels[side]], np.int32)
        if len(points):
            cv2.polylines(canvas, [points], False, colour, 1, cv2.LINE_AA)
            for x, y in points:
                cv2.circle(canvas, (int(x), int(y)), 3, colour, -1)
    caption = f"{current + 1}/{FRAME_COUNT}   LMB: left   RMB: right   space: next   b: back   u: undo   q: quit"
    text_colour = (255, 255, 255) if canvas[20, 640].mean() < 128 else (0, 0, 0)
    cv2.putText(canvas, caption, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, text_colour, 1, cv2.LINE_AA)
    cv2.imshow("labels", canvas)
    key = cv2.waitKey(30) & 0xFF
    if key == ord(" "):
        labels.setdefault(str(numbers[current]), {"left": [], "right": []})
        json.dump(labels, open(labels_path, "w"))
        if current == FRAME_COUNT - 1:
            break
        current += 1
    elif key == ord("b"):
        current = max(0, current - 1)
    elif key == ord("u") and history:
        number, side = history.pop()
        labels[number][side].pop()
    elif key == ord("q") or cv2.getWindowProperty("labels", cv2.WND_PROP_VISIBLE) < 1:
        break
json.dump(labels, open(labels_path, "w"))
print("saved frames:", len(labels), "of", FRAME_COUNT, "->", labels_path)
