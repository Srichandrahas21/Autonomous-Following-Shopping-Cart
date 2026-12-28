"""Camera tracking + encoder commissioning. Motion tuning stays on the ESP32.
Use: python cart.py --sensor-test, --encoder-test, or no flag for following.
"""
import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import threading
import time
import traceback

from protocol import Link, Observation, Shared, ESP32_IP, MAX_OBSERVATION_AGE

CAMERA_URL = "http://192.168.4.1:81/stream"
MODEL_PATH = Path(__file__).with_name("yolo11n.pt")
CONFIDENCE = 0.50
DETECT_CONFIDENCE = 0.25
CONTINUE_CONFIDENCE = 0.30
IMAGE_SIZE = 416
WINDOW = "Smart Cart Tracking"
# Display guides only; they do NOT create a 40%-wide steering dead zone.
ZONE_WIDTH = 0.40
CUSHION_WIDTH = 0.20
ZONE_HEIGHT = 0.70
# Optional quality gates: enable only after measuring typical camera images.
MIN_BLUR_SCORE = 0.0
MIN_BRIGHTNESS = 0.0
MAX_BRIGHTNESS = 255.0
MAX_CENTER_JUMP = 0.45  # Fraction of full image width, between successive frames.


@dataclass(frozen=True)
class Captured:
    image: object
    frame_id: int
    at: float
    nonce: int
    boot: int


def offset_from_box(box, width):
    if width <= 0 or len(box) != 4 or not all(math.isfinite(x) for x in box):
        raise ValueError("Invalid box")
    x1,y1,x2,y2 = box
    if x2 <= x1 or y2 <= y1:
        raise ValueError("Empty box")
    return max(-1.0, min(1.0, ((x1+x2)*0.5-width*0.5)/(width*0.5)))


def continuation_box(box, previous):
    """A weak detection may only continue a nearby existing selected track."""
    if previous is None or len(previous) != 4:
        return False
    x1,y1,x2,y2 = box
    a1,b1,a2,b2 = previous
    w,h,pw,ph = x2-x1,y2-y1,a2-a1,b2-b1
    if min(w,h,pw,ph) <= 0:
        return False
    ratio = w*h/(pw*ph)
    intersection = max(0,min(x2,a2)-max(x1,a1))*max(0,min(y2,b2)-max(y1,b1))
    overlap = intersection/(w*h+pw*ph-intersection)
    nearby = abs((x1+x2-a1-a2)/2) <= .30*max(w,pw) and abs((y1+y2-b1-b2)/2) <= .30*max(h,ph)
    return .4 <= ratio <= 2.5 and (overlap >= .10 or nearby)


def usable_tracks(ids, boxes, scores, selected, previous=None, gap=float("inf")):
    accepted = []
    for ident,box,score in zip(ids,boxes,scores):
        if len(box) != 4 or not all(math.isfinite(v) for v in box) or not math.isfinite(score):
            continue
        x1,y1,x2,y2 = box
        if x2-x1 < 8 or y2-y1 < 16:
            continue
        if score >= CONFIDENCE:
            accepted.append((ident,box,float(score)))
        elif (ident == selected and score >= CONTINUE_CONFIDENCE and
              0 <= gap <= .25 and continuation_box(box,previous)):
            accepted.append((ident,box,float(score)))
    return accepted

def status_lines(mode, selected, typed, reason, age_text, telemetry):
    lines = [
        f"{mode} | ID {selected} | Type ID: {typed}",
        "F follow | D pause | R reselect | Q quit",
    ]

    if telemetry is not None:
        lines.append(
            f"Speed L/R {telemetry.left_speed:.2f}/"
            f"{telemetry.right_speed:.2f} m/s"
        )

    return lines

# def status_lines(mode, selected, typed, reason, age_text, telemetry):
#     lines = [f"{mode} | ID {selected} | Type ID: {typed} | {reason}",
#              "F follow | D pause | R reselect | Space STOP | Q quit",
#              age_text]
#     if telemetry is not None:
#         t = telemetry
#         lines[2] += f" | {t.mode}: {t.reason} | d={t.raw_distance:.2f}m"
#         lines.append(f"Speed L/R {t.left_speed:.2f}/{t.right_speed:.2f} m/s | "
#                      f"Target {t.left_target:.2f}/{t.right_target:.2f} | "
#                      f"PWM {t.left_pwm}/{t.right_pwm}")
#     return lines


class Capture(threading.Thread):
    def __init__(self, shared, cv2, url):
        super().__init__(daemon=True, name="camera-reader")
        self.s,self.cv2,self.url = shared,cv2,url

    def run(self):
        cv2 = self.cv2
        sequence = 0  # Never restart frame IDs when the camera reconnects.
        backoff = 0.25
        while not self.s.quit.is_set():
            cap = None
            try:
                cap = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG, [
                    cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 4000,
                    cv2.CAP_PROP_READ_TIMEOUT_MSEC, 700,
                ])
                if not cap.isOpened():
                    raise RuntimeError("Camera unavailable; reconnecting")
                failures = 0
                while not self.s.quit.is_set():
                    ok, frame = cap.read()
                    now = time.monotonic()
                    if not ok or frame is None or frame.size == 0:
                        failures += 1
                        with self.s.lock:
                            self.s.capture = None
                            self.s.observation = None
                            self.s.camera_error = "Camera frame delayed"
                            self.s.hold("Camera frame delayed", now)
                        if failures >= 3:
                            raise RuntimeError("Camera reads failed; reconnecting")
                        self.s.quit.wait(0.03)
                        continue
                    failures = 0
                    backoff = 0.25
                    sequence += 1
                    with self.s.lock:
                        t = self.s.telemetry
                        self.s.capture = Captured(frame,sequence,now,
                                                 t.nonce if t else 0,t.boot if t else 0)
                        self.s.camera_error = ""
            except Exception as error:
                with self.s.lock:
                    self.s.capture = None
                    self.s.observation = None
                    self.s.camera_error = str(error)
                    self.s.hold(str(error))
                print("Camera:", error, flush=True)
            finally:
                if cap is not None:
                    cap.release()
            if not self.s.quit.is_set():
                self.s.quit.wait(backoff)
                backoff = min(backoff*2, 2.0)


class Vision(threading.Thread):
    def __init__(self, shared, cv2, model):
        super().__init__(daemon=True, name="vision")
        self.s,self.cv2,self.model = shared,cv2,model

    def run(self):
        previous_frame = -1
        previous_target = None
        previous_target_at = 0.0
        previous_box = None
        previous_epoch = -1
        try:
            while not self.s.quit.is_set():
                with self.s.lock:
                    frame = self.s.capture
                    selected,epoch = self.s.selected,self.s.epoch
                if epoch != previous_epoch:
                    previous_target = None
                    previous_box = None
                    previous_epoch = epoch
                if frame is None or frame.frame_id == previous_frame:
                    time.sleep(0.003)
                    continue
                previous_frame = frame.frame_id
                if time.monotonic()-frame.at > MAX_OBSERVATION_AGE:
                    continue
                gray = self.cv2.cvtColor(frame.image,self.cv2.COLOR_BGR2GRAY)
                brightness = float(gray.mean())
                blur = float(self.cv2.Laplacian(gray,self.cv2.CV_64F).var()) if MIN_BLUR_SCORE else None
                quality_ok = (MIN_BRIGHTNESS<=brightness<=MAX_BRIGHTNESS and
                              (blur is None or blur>=MIN_BLUR_SCORE))
                try:
                    results = self.model.track(frame.image,persist=True,classes=[0],
                        tracker="botsort.yaml",conf=DETECT_CONFIDENCE,imgsz=IMAGE_SIZE,verbose=False)
                    if not results:
                        raise RuntimeError("Detector returned no result object")
                    result = results[0]
                except Exception as error:
                    traceback.print_exc()
                    with self.s.lock:
                        self.s.observation = None
                        self.s.hold("Vision error: " + str(error))
                    self.s.quit.wait(0.1)
                    continue
                boxes = []
                ids = []
                target_confidence = 0.0
                if result.boxes is not None and result.boxes.id is not None:
                    ids = result.boxes.id.int().cpu().tolist()
                    xyxy = result.boxes.xyxy.cpu().tolist()
                    confidence = result.boxes.conf.cpu().tolist()
                    boxes = usable_tracks(ids,xyxy,confidence,selected,previous_box,frame.at-previous_target_at)
                    target_confidence = max((float(c) for ident,c in zip(ids,confidence)
                                             if ident == selected and math.isfinite(float(c))),default=0.0)
                candidates = [box for ident,box,conf in boxes if ident==selected]
                target = candidates[0] if len(candidates)==1 else None
                offset = offset_from_box(target,frame.image.shape[1]) if target else None
                reason = "OK"
                good = target is not None and quality_ok
                if not quality_ok: reason = "Image quality gate"
                elif target is None: reason = "Selected target not detected"
                if len(candidates)>1: reason = "Ambiguous selected target"
                if (good and previous_target is not None and
                        frame.at-previous_target_at <= MAX_OBSERVATION_AGE and
                        abs(offset-previous_target)>2*MAX_CENTER_JUMP):
                    good = False
                    reason = "Abrupt target jump"
                finished = time.monotonic()
                if finished-frame.at > MAX_OBSERVATION_AGE:
                    good = False
                    reason = "Processing/frame age exceeded limit"
                if good:
                    previous_target = offset
                    previous_target_at = frame.at
                    previous_box = target
                observation = Observation(frame.frame_id,frame.at,finished,frame.nonce,
                    frame.boot,epoch,selected,offset,good,reason,target_confidence,tuple(ids[:20]))
                with self.s.lock:
                    self.s.display = (frame,boxes,brightness,blur)
                    if self.s.epoch == epoch and self.s.selected == selected:
                        self.s.observe(observation, finished)
        except Exception as error:
            traceback.print_exc()
            with self.s.lock:
                self.s.observation = None
                self.s.pause("Vision worker stopped; check terminal, then restart program")


def encoder_terminal(args):
    shared = Shared(calibration=True)
    link = Link(shared,args.esp,args.log)
    link.start()
    baseline = (0,0)
    lifted = False
    print("Encoder commissioning. Initially no motor movement.")
    print("status | zero | reset | stop | lifted | left | right | both | q")
    print("Rotate a lifted wheel by hand; use status to inspect counts.")
    try:
        while True:
            command = input("encoder> ").strip().lower()
            if command in {"q","quit"}: break
            with shared.lock:
                t = shared.telemetry
            if command == "lifted":
                lifted = input("Type LIFTED after securing both wheels off the floor: ").strip()=="LIFTED"
            elif command in {"left","right","both"}:
                if not lifted:
                    print("First secure the cart and use lifted. Tests last two seconds.")
                elif not t or time.monotonic()-t.received>0.5:
                    print("ESP32 not connected.")
                elif t.mode in {"TEST","FOLLOW","PAUSE","FAULT"}:
                    print("Stop/reset first. Device state:",t.mode,t.reason)
                else:
                    with shared.lock: shared.test_request = {"left":3,"right":4,"both":5}[command]
            elif command == "reset": shared.reset()
            elif command == "stop":
                link.test_until = 0
                with shared.lock: shared.test_request = None
            elif command == "zero":
                if t: baseline = (t.left_ticks,t.right_ticks)
            elif command in {"status",""}:
                if t:
                    print(f"{t.mode} / {t.reason}; distance={t.raw_distance:.3f} m")
                    print(f"Raw count delta LEFT={t.left_ticks-baseline[0]}, RIGHT={t.right_ticks-baseline[1]}")
                    print(f"Speed L/R={t.left_speed:.3f}/{t.right_speed:.3f} m/s; PWM={t.left_pwm}/{t.right_pwm}")
                    print(f"Invalid transitions L/R={t.left_errors}/{t.right_errors}; calibrated={t.calibrated}")
                else: print("Waiting for ESP32. Join ESP32-CAM-MB Wi-Fi; main IP",args.esp)
            else: print("status | zero | reset | stop | lifted | left | right | both | q")
    except (KeyboardInterrupt,EOFError): pass
    finally: link.close()


def sensor_terminal(args):
    """Watch the integrated ultrasonic path while continuously requesting STOP."""
    shared = Shared(calibration=True)
    link = Link(shared,args.esp,args.log)
    link.start()
    print("Ultrasonic monitor: motor drive stays OFF. Ctrl+C exits.")
    try:
        while True:
            with shared.lock:
                t = shared.telemetry
            if not t or time.monotonic()-t.received > 0.5:
                print("Waiting for ESP32 at",args.esp,"on ESP32-CAM-MB Wi-Fi...")
            elif t.raw_distance < 0:
                print(f"{t.mode}: no valid echo. Check target and sensor wiring.")
            else:
                print(f"Raw: {100*t.raw_distance:.1f} cm | "
                      f"Filtered: {100*t.distance:.1f} cm | "
                      f"PWM L/R: {t.left_pwm}/{t.right_pwm}")
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        link.close()


def tracking(args):
    import cv2
    from ultralytics import YOLO
    import numpy as np
    if not args.model.is_file():
        raise FileNotFoundError(f"Place yolo11n.pt beside cart.py or use --model. Missing: {args.model}")
    model = YOLO(str(args.model))
    if model.names.get(0) != "person":
        raise RuntimeError("Model class 0 must be person")
    # Warm up before camera/control so first inference cannot command movement.
    model.predict(np.zeros((480,640,3),dtype=np.uint8),classes=[0],imgsz=IMAGE_SIZE,verbose=False)
    shared = Shared()
    link = Link(shared,args.esp,args.log)
    capture = Capture(shared,cv2,args.camera)
    vision = Vision(shared,cv2,model)
    typed = ""
    cv2.namedWindow(WINDOW,cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW,1280,720)
    link.start();capture.start();vision.start()
    try:
        while not shared.quit.is_set():
            now = time.monotonic()
            with shared.lock:
                shared.ui_at = now
                display,t = shared.display,shared.telemetry
                selected,mode,reason = shared.selected,shared.mode,shared.reason
                error = shared.camera_error
            if display:
                captured,boxes,brightness,blur = display
                image = captured.image.copy()
                h,w = image.shape[:2]
                for ident,box,conf in boxes:
                    if selected is not None and ident != selected: continue
                    x1,y1,x2,y2 = [int(x) for x in box]
                    color = (0,255,0) if ident==selected else (0,255,255)
                    cv2.rectangle(image,(x1,y1),(x2,y2),color,2)
                    cv2.putText(image,f"ID {ident}",(x1,max(20,y1-8)),cv2.FONT_HERSHEY_SIMPLEX,.6,color,2)
                for fraction,color in [(ZONE_WIDTH,(255,255,255)),(CUSHION_WIDTH,(255,255,0))]:
                    cv2.rectangle(image,(int(w*(1-fraction)/2),int(h*(1-ZONE_HEIGHT)/2)),
                        (int(w*(1+fraction)/2),int(h*(1+ZONE_HEIGHT)/2)),color,1)
                age = now-captured.at
                age_text = f"Host frame age {age*1000:.0f}ms"
            else:
                image = np.zeros((480,640,3),dtype=np.uint8)
                h,w = image.shape[:2]
                age_text = error or "Waiting for video"
            # A separate compact header preserves the full camera image below it.
            text = status_lines(mode,selected,typed,reason,age_text,t)
            header = np.zeros((80,w,3),dtype=np.uint8)
            for i,line in enumerate(text):
                cv2.putText(header,line[:110],(7,16+i*19),cv2.FONT_HERSHEY_SIMPLEX,.40,(255,255,255),1)
            cv2.imshow(WINDOW,np.concatenate((header,image),axis=0))
            key = cv2.waitKey(10)&255
            if key in (ord('q'),ord('Q')): break
            if key == 32: shared.fail("User STOP")
            elif key in (ord('d'),ord('D')): shared.pause()
            elif key in (ord('r'),ord('R')): shared.reset();typed=""
            elif key in (ord('f'),ord('F')): shared.arm()
            elif selected is None:
                if ord('0')<=key<=ord('9') and len(typed)<7: typed+=chr(key)
                elif key in (8,127): typed=typed[:-1]
                elif key in (10,13) and typed:
                    candidate=int(typed);typed=""
                    with shared.lock:
                        if shared.must_reselect: shared.reason="Press R before selecting again"
                        elif display and now-display[0].at<MAX_OBSERVATION_AGE and candidate in [x[0] for x in display[1]]:
                            shared.selected=candidate;shared.epoch+=1;shared.observation=None
                            shared.reason="Target selected; wait for fresh detection, then F"
                        else: shared.reason="ID not visible in a fresh frame"
            if cv2.getWindowProperty(WINDOW,cv2.WND_PROP_VISIBLE)<1: break
    finally:
        shared.fail("Closing")
        link.close()
        capture.join(timeout=1.0);vision.join(timeout=1.0)
        cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--encoder-test",action="store_true")
    modes.add_argument("--sensor-test",action="store_true")
    parser.add_argument("--esp",default=ESP32_IP)
    parser.add_argument("--camera",default=CAMERA_URL)
    parser.add_argument("--model",type=Path,default=MODEL_PATH)
    parser.add_argument("--log",default=f"logs/cart_{time.strftime('%Y%m%d_%H%M%S')}.csv")
    args=parser.parse_args()
    try:
        socket_check = __import__('socket')
        socket_check.inet_aton(args.esp)
        if args.sensor_test: sensor_terminal(args)
        elif args.encoder_test: encoder_terminal(args)
        else: tracking(args)
    except KeyboardInterrupt:
        return 0
    except Exception:
        traceback.print_exc()
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
