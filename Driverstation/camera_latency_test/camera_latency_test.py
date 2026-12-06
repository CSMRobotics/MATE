#!/usr/bin/env python3
"""
Thanks Qwen 3.5-9B + Claude Sonnet 5.5

Camera Stream Latency Test

Measures end-to-end latency of an RTSP camera stream:

1. Opens a black window.
2. Opens the RTSP stream through GStreamer (rtspsrc ! decodebin ! ...).
3. You hold the camera up to the black window.
4. On click / SPACE, an automatic run of N trials (default 20) begins. Each
   trial flashes the window white and records the time.
5. The first decoded frame that is clearly brighter than the black baseline
   stops the clock; the difference is the latency.
6. Every trial and a final summary are written to a .txt file in the current
   working directory (latency_results_<timestamp>.txt).

Usage:
    ./camera_latency_test.py rtsp://192.168.0.42:8554/front

Controls: click or SPACE = start the run, Q / ESC = quit.

Notes:
  * The measurement covers camera capture + encode + network + decode up to
    the appsink. It includes the monitor's own display latency and the
    camera's exposure time (typically a few tens of ms) but not the latency
    of whatever you use to *view* the stream afterwards.
  * Requires: python3-gi, gir1.2-gstreamer-1.0, gstreamer1.0-plugins-good/bad,
    gstreamer1.0-libav, python3-tk.
"""

import argparse
import collections
import datetime
import os
import statistics
import sys
import threading
import time
import tkinter as tk

try:
    import gi
    gi.require_version("Gst", "1.0")
    from gi.repository import Gst
except (ImportError, ValueError) as exc:
    print(f"FATAL ERROR: GStreamer Python bindings are not available: {exc}",
          file=sys.stderr)
    print("Install them, e.g.: sudo apt install python3-gi gir1.2-gstreamer-1.0 "
          "gstreamer1.0-plugins-good gstreamer1.0-plugins-bad gstreamer1.0-libav",
          file=sys.stderr)
    sys.exit(1)


# Frames are scaled down to this size and converted to grayscale in the
# pipeline, so brightness estimation is trivial and cheap.
SCALE_W, SCALE_H = 64, 48
BASELINE_FRAMES = 15        # frames averaged to establish the "black" level
POLL_MS = 4                 # UI/bus polling interval
CONNECT_TIMEOUT_S = 15.0    # give up if no frame arrives in this time
SETTLE_S = 2.0              # pause after each measurement before re-arming
MAX_BASELINE = 128          # refuse to measure if the camera doesn't see dark


def parse_args():
    p = argparse.ArgumentParser(
        description="Test end-to-end latency of an RTSP camera stream.")
    p.add_argument("rtsp_endpoint", type=str,
                   help="RTSP endpoint, e.g. rtsp://192.168.0.42:8554/front")
    p.add_argument("--threshold", type=float, default=30.0,
                   help="Brightness rise (0-255) over baseline that counts as "
                        "'white' (default: 30)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="Seconds to wait for white after a flash (default: 5)")
    p.add_argument("--trials", type=int, default=20,
                   help="Number of trials to run (default: 20)")
    p.add_argument("--output", type=str, default=None,
                   help="Results file (default: ./latency_results_<timestamp>.txt)")
    p.add_argument("--tcp", action="store_true",
                   help="Force RTSP over TCP (useful if UDP is blocked)")
    p.add_argument("--fullscreen", action="store_true",
                   help="Use a fullscreen window")
    return p.parse_args()


def build_pipeline(endpoint, use_tcp):
    """Build: rtspsrc ! decodebin ! videoconvert ! videoscale ! gray ! appsink."""
    proto = " protocols=tcp" if use_tcp else ""
    desc = (
        f"rtspsrc name=src latency=0{proto} "
        "! decodebin "
        "! videoconvert "
        "! videoscale "
        f"! video/x-raw,format=GRAY8,width={SCALE_W},height={SCALE_H} "
        "! appsink name=sink emit-signals=true sync=false"
    )
    pipeline = Gst.parse_launch(desc)  # raises GLib.Error on bad description
    # Set the location as a property so odd characters can't break parsing.
    pipeline.get_by_name("src").set_property("location", endpoint)
    return pipeline


class LatencyTestApp:
    # States
    CONNECTING = "connecting"
    CALIBRATING = "calibrating"
    READY = "ready"
    FLASHED = "flashed"
    SETTLING = "settling"
    DONE = "done"
    ERROR = "error"

    def __init__(self, endpoint, threshold, timeout, use_tcp, fullscreen,
                 trials, output_path):
        self.endpoint = endpoint
        self.threshold = threshold
        self.timeout = timeout
        self.exit_code = 0
        self.total_trials = trials
        self.output_path = output_path
        self.run_active = False
        self.trials_done = 0
        self.failures = 0
        self.out = None
        self.summary_written = False

        # Open the results file up front so a bad path fails before the UI.
        try:
            self.out = open(self.output_path, "w")
        except OSError as exc:
            self._fatal(f"Cannot write results file {self.output_path}: {exc}")
        self._write(f"Camera latency test\n"
                    f"Date:      {datetime.datetime.now():%Y-%m-%d %H:%M:%S}\n"
                    f"Endpoint:  {endpoint}\n"
                    f"Trials:    {trials}\n"
                    f"Threshold: {threshold} (brightness rise, 0-255)\n"
                    f"Timeout:   {timeout} s\n\n"
                    f"Trial  Latency\n")

        self.state = self.CONNECTING
        self.start_time = time.monotonic()
        self.frame_lock = threading.Lock()
        self.pending_frames = collections.deque()  # (arrival_time, brightness)
        self.baseline_buf = collections.deque(maxlen=BASELINE_FRAMES)
        self.baseline = None
        self.flash_time = None
        self.settle_until = 0.0
        self.results = []
        self.last_message = ""

        # --- GStreamer ---------------------------------------------------
        Gst.init(None)
        try:
            self.pipeline = build_pipeline(endpoint, use_tcp)
        except Exception as exc:
            self._fatal(f"Failed to build pipeline: {exc}")
        self.bus = self.pipeline.get_bus()
        self.sink = self.pipeline.get_by_name("sink")
        self.sink.connect("new-sample", self._on_new_sample)

        ret = self.pipeline.set_state(Gst.State.PLAYING)
        if ret == Gst.StateChangeReturn.FAILURE:
            self._fatal(f"Could not start pipeline for {endpoint}")
        print(f"Connecting to {endpoint} ...", file=sys.stderr)

        # --- Tk window ---------------------------------------------------
        try:
            self.root = tk.Tk()
        except tk.TclError as exc:
            self.pipeline.set_state(Gst.State.NULL)
            self._fatal(f"Cannot open a window (is a display available?): {exc}")
        self.root.title("Camera Latency Test")
        self.root.geometry("800x600")
        self.root.configure(bg="black")
        if fullscreen:
            self.root.attributes("-fullscreen", True)
        self.label = tk.Label(self.root, text="", font=("Arial", 22),
                              bg="black", fg="#00aa00", justify="center",
                              wraplength=700)
        self.label.pack(fill=tk.BOTH, expand=True)

        for widget in (self.root, self.label):
            widget.bind("<Button-1>", lambda e: self.flash())
        self.root.bind("<space>", lambda e: self.flash())
        self.root.bind("<q>", lambda e: self.quit())
        self.root.bind("<Escape>", lambda e: self.quit())
        self.root.protocol("WM_DELETE_WINDOW", self.quit)

        self._set_text("Connecting to camera...")
        self.root.after(POLL_MS, self._tick)

    # ------------------------------------------------------------------
    # Error helpers
    # ------------------------------------------------------------------
    @staticmethod
    def _fatal(msg):
        print(f"FATAL ERROR: {msg}", file=sys.stderr)
        sys.exit(1)

    def _enter_error(self, msg):
        """Show an error in the window and keep it open so it can be read."""
        print(f"ERROR: {msg}", file=sys.stderr)
        print(f"Please check that the camera is streaming at: {self.endpoint}",
              file=sys.stderr)
        self.state = self.ERROR
        self.exit_code = 1
        self._show_black()
        self._set_text(f"ERROR: {msg}\n\nPlease check the stream at:\n"
                       f"{self.endpoint}\n\n(press Q to quit)", fg="#dd3333")

    # ------------------------------------------------------------------
    # GStreamer callbacks (streaming thread)
    # ------------------------------------------------------------------
    def _on_new_sample(self, sink):
        now = time.monotonic()  # stamp as early as possible
        sample = sink.emit("pull-sample")
        if sample is None:
            return Gst.FlowReturn.OK
        buf = sample.get_buffer()
        ok, info = buf.map(Gst.MapFlags.READ)
        if ok:
            try:
                data = info.data
                brightness = sum(data) / len(data) if len(data) else 0.0
            finally:
                buf.unmap(info)
            with self.frame_lock:
                self.pending_frames.append((now, brightness))
        return Gst.FlowReturn.OK

    def _poll_bus(self):
        """Poll the bus from the Tk loop (no GLib main loop is running)."""
        mask = Gst.MessageType.ERROR | Gst.MessageType.EOS | Gst.MessageType.WARNING
        while True:
            msg = self.bus.pop_filtered(mask)
            if msg is None:
                return
            if msg.type == Gst.MessageType.ERROR:
                err, debug = msg.parse_error()
                print(f"GStreamer debug info: {debug}", file=sys.stderr)
                self._enter_error(f"Stream error: {err.message}")
                return
            if msg.type == Gst.MessageType.EOS:
                self._enter_error("End of stream reached")
                return
            if msg.type == Gst.MessageType.WARNING:
                warn, _ = msg.parse_warning()
                print(f"GStreamer warning: {warn.message}", file=sys.stderr)

    # ------------------------------------------------------------------
    # UI helpers
    # ------------------------------------------------------------------
    def _set_text(self, text, fg="#00aa00"):
        self.last_message = text
        self.label.config(text=text, fg=fg)

    def _show_white(self):
        self.root.configure(bg="white")
        self.label.config(text="", bg="white")

    def _show_black(self):
        self.root.configure(bg="black")
        self.label.config(bg="black")

    def _summary(self):
        if not self.results:
            return ""
        r = self.results
        return (f"\n\nMeasurements: {len(r)}   "
                f"mean {statistics.mean(r) * 1000:.0f} ms   "
                f"min {min(r) * 1000:.0f} ms   max {max(r) * 1000:.0f} ms")

    # ------------------------------------------------------------------
    # Measurement logic (Tk thread)
    # ------------------------------------------------------------------
    def flash(self):
        """User click / SPACE: begin the automatic run."""
        if self.state == self.READY and not self.run_active:
            self.run_active = True
            self._start_flash()

    def _start_flash(self):
        """Flash white and start the clock. Returns True if the flash started."""
        self.baseline = sum(self.baseline_buf) / len(self.baseline_buf)
        if self.baseline > MAX_BASELINE:
            self._set_text("The camera doesn't see a dark scene.\n"
                           "Hold the camera up to this black window.")
            return False
        self._show_white()
        self.root.update()                    # force the redraw right now
        self.flash_time = time.monotonic()    # start the clock
        self.state = self.FLASHED
        return True

    def _write(self, text):
        if self.out is not None:
            try:
                self.out.write(text)
                self.out.flush()
            except OSError as exc:
                print(f"WARNING: could not write results file: {exc}",
                      file=sys.stderr)

    def _stats_text(self):
        r = self.results
        lines = [f"Trials run:  {self.trials_done} of {self.total_trials}",
                 f"Successful:  {len(r)}",
                 f"Timeouts:    {self.failures}"]
        if r:
            lines += [f"Mean:        {statistics.mean(r) * 1000:.1f} ms",
                      f"Median:      {statistics.median(r) * 1000:.1f} ms"]
            if len(r) > 1:
                lines.append(f"Std dev:     {statistics.stdev(r) * 1000:.1f} ms")
            lines += [f"Min:         {min(r) * 1000:.1f} ms",
                      f"Max:         {max(r) * 1000:.1f} ms"]
        return "\n".join(lines)

    def close_results(self):
        """Write the summary (once) and close the results file."""
        if self.out is None or self.summary_written:
            return
        self.summary_written = True
        self._write("\nSummary\n-------\n" + self._stats_text() + "\n")
        try:
            self.out.close()
        except OSError:
            pass
        print(f"Results written to {self.output_path}", file=sys.stderr)

    def _finish(self, latency, detected):
        self._show_black()
        self.trials_done += 1
        n = self.trials_done
        if detected:
            self.results.append(latency)
            print(f"Trial {n}/{self.total_trials}: {latency * 1000:.1f} ms", flush=True)
            self._write(f"{n:5d}  {latency * 1000:8.1f} ms\n")
            text = f"Trial {n}/{self.total_trials}: {latency * 1000:.0f} ms"
        else:
            self.failures += 1
            print(f"Trial {n}/{self.total_trials}: no white detected within "
                  f"{self.timeout:.0f}s", file=sys.stderr)
            self._write(f"{n:5d}  timeout (no white within {self.timeout:.0f}s)\n")
            text = (f"Trial {n}/{self.total_trials}: no white detected.\n"
                    "Is the camera pointed at this window?")

        if n >= self.total_trials:
            self.state = self.DONE
            self.run_active = False
            self.close_results()
            self._set_text("Done!\n\n" + self._stats_text() +
                           f"\n\nSaved to {os.path.basename(self.output_path)}"
                           "\n(press Q to quit)")
            return

        self.state = self.SETTLING
        self.settle_until = time.monotonic() + SETTLE_S
        self._set_text(text + "\n" + self._mean_text())

    def _mean_text(self):
        if not self.results:
            return ""
        return f"Running mean: {statistics.mean(self.results) * 1000:.0f} ms"

    def _handle_frame(self, t, brightness):
        if self.state in (self.CONNECTING, self.CALIBRATING, self.READY):
            self.baseline_buf.append(brightness)
            if self.state == self.CONNECTING:
                print("Receiving video.", file=sys.stderr)
                self.state = self.CALIBRATING
            if self.state == self.CALIBRATING and len(self.baseline_buf) >= BASELINE_FRAMES:
                self.state = self.READY
                if not self.run_active:
                    self._set_text("Hold the camera up to this black window,\n"
                                   f"then click (or press SPACE) to run "
                                   f"{self.total_trials} trials.")
        elif self.state == self.FLASHED:
            if t >= self.flash_time and brightness - self.baseline >= self.threshold:
                self._finish(t - self.flash_time, detected=True)

    def _tick(self):
        if self.state != self.ERROR:
            self._poll_bus()

        if self.state not in (self.ERROR, self.DONE):
            with self.frame_lock:
                frames = list(self.pending_frames)
                self.pending_frames.clear()
            for t, b in frames:
                self._handle_frame(t, b)

            now = time.monotonic()
            if self.state == self.READY and self.run_active:
                self._start_flash()
            elif self.state == self.CONNECTING and now - self.start_time > CONNECT_TIMEOUT_S:
                self._enter_error(f"No video received after {CONNECT_TIMEOUT_S:.0f}s")
            elif self.state == self.FLASHED and now - self.flash_time > self.timeout:
                self._finish(0.0, detected=False)
            elif self.state == self.SETTLING and now >= self.settle_until:
                # Re-learn the black baseline, discarding stale (white) frames.
                with self.frame_lock:
                    self.pending_frames.clear()
                self.baseline_buf.clear()
                self.state = self.CALIBRATING

        self.root.after(POLL_MS, self._tick)

    # ------------------------------------------------------------------
    def quit(self):
        self.root.quit()

    def run(self):
        try:
            self.root.mainloop()
        finally:
            self.close_results()
            self.pipeline.set_state(Gst.State.NULL)
            try:
                self.root.destroy()
            except tk.TclError:
                pass
        return self.exit_code


def main():
    args = parse_args()

    print("\n=== Camera Latency Test ===")
    print(f"RTSP Endpoint: {args.rtsp_endpoint}")
    print("A black window will open. Hold the camera up to it, then click\n"
          f"(or press SPACE) to run {args.trials} flash trials automatically.\n"
          "Press Q or ESC to quit.\n", flush=True)

    if args.trials < 1:
        print("FATAL ERROR: --trials must be at least 1", file=sys.stderr)
        sys.exit(1)
    output_path = args.output or os.path.join(
        os.getcwd(),
        f"latency_results_{datetime.datetime.now():%Y%m%d_%H%M%S}.txt")

    app = None
    code = 0
    try:
        app = LatencyTestApp(args.rtsp_endpoint, args.threshold, args.timeout,
                             args.tcp, args.fullscreen, args.trials, output_path)
        code = app.run()
    except KeyboardInterrupt:
        print("\nTest interrupted by user.", file=sys.stderr)
        if app is not None:
            app.close_results()
    finally:
        if app is not None and app.trials_done:
            print("\n=== Summary ===")
            print(app._stats_text())
        print("Camera stream closed.")
    sys.exit(code)


if __name__ == "__main__":
    main()