import serial
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from collections import deque
import datetime
import time
import os

PORT = 'COM3'  # change this to your board's port
BAUD = 115200
GOOD_DEG = 10.0  # matches the firmware
BAD_DEG = 23.0   # matches the firmware
LIVE_WINDOW_SEC = 60
MIN_DISTANCE = 559
SAVE_DIR = os.path.join(os.path.expanduser("~"), "Desktop", "PostureGraphs")

all_times = []
all_tilts = []
all_dist_times = []
all_dist_vals = []

live_times = deque()
live_tilts = deque()
live_dist_times = deque()
live_dist_vals = deque()

session_wall_start = None
last_raw_ms = None
ms_offset = 0

total_samples = 0
dist_total_samples = 0
good_samples = 0
dist_good_samples = 0
warn_samples = 0
dist_warn_samples = 0
bad_samples = 0
dist_bad_samples = 0
bad_streak_start = None
dist_bad_streak_start = None
max_bad_duration = 0.0
dist_max_bad_duration = 0.0
session_start_ms = None
WARNING_FACTOR = 1.10

ser = serial.Serial()
ser.port     = PORT
ser.baudrate = BAUD
ser.timeout  = 1
ser.dtr      = False   # prevent DTR/RTS pulse from resetting the ESP32 on connect
ser.rts      = False
ser.open()
session_wall_start = time.time()

def try_reconnect():
    try:
        if ser.is_open:
            ser.close()
    except Exception:
        pass
    try:
        ser.open()
        print("# Reconnected to", PORT)
    except Exception:
        pass

def serial_bytes_waiting():
    try:
        return ser.in_waiting
    except (serial.SerialException, OSError):
        try_reconnect()
        return 0

fig, (ax, ax_dist, ax_stats) = plt.subplots(3, 1, figsize=(11, 6),
                                    gridspec_kw={'height_ratios': [3, 3, 1]}, constrained_layout = True)
fig.suptitle('Posture Monitor', fontsize=13, fontweight='bold')

def save_full_session():
        
    if total_samples == 0:
        return
    ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    pctg = 100 * good_samples / total_samples
    pctw = 100 * warn_samples / total_samples
    pctb = 100 * bad_samples / total_samples
    dist_pctg = 100 * dist_good_samples / max(dist_total_samples, 1)
    dist_pctw = 100 * dist_warn_samples / max(dist_total_samples, 1)
    dist_pctb = 100 * dist_bad_samples / max(dist_total_samples, 1)
    summary = (f"Posture Session Summary — {ts}\n"
               f"Good:    {pctg:.0f}%\n"
               f"Warning: {pctw:.0f}%\n"
               f"Bad:     {pctb:.0f}%\n"
               f"Longest bad streak: {max_bad_duration:.1f}s\n")
    dist_summary = (f"Distance Session Summary — {ts}\n"
               f"Good:    {dist_pctg:.0f}%\n"
               f"Warning: {dist_pctw:.0f}%\n"
               f"Bad:     {dist_pctb:.0f}%\n"
               f"Longest bad streak: {dist_max_bad_duration:.1f}s\n")
    print(summary)
    print(dist_summary)

    fig_save, (ax_save, ax_save_dist, ax_save_stats) = plt.subplots(3, 1, figsize=(14, 6),
                                                       gridspec_kw={'height_ratios': [3, 3, 1]})
    fig_save.suptitle('Posture Session — Full Record', fontsize=13, fontweight='bold')

    ax_save.axhspan(0, GOOD_DEG, alpha=0.12, color='green')
    ax_save.axhspan(GOOD_DEG, BAD_DEG, alpha=0.12, color='gold')
    ax_save.axhspan(BAD_DEG, 90, alpha=0.12, color='red')
    ax_save.axhline(GOOD_DEG, color='green', linestyle='--', linewidth=0.8, alpha=0.6)
    ax_save.axhline(BAD_DEG, color='red', linestyle='--', linewidth=0.8, alpha=0.6)
    ax_save.plot(all_times, all_tilts, color='steelblue', linewidth=1.2)
    ax_save.set_ylim(0, 60)
    ax_save.set_ylabel('Tilt (degrees)')
    ax_save.set_xlabel('Time (seconds)')

    ax_save_dist.axhspan(0, MIN_DISTANCE, alpha=0.12, color='red')
    ax_save_dist.axhspan(MIN_DISTANCE, MIN_DISTANCE * WARNING_FACTOR, alpha=0.12, color='gold')
    ax_save_dist.axhspan(MIN_DISTANCE * WARNING_FACTOR, 2000, alpha=0.12, color='green')
    ax_save_dist.axhline(MIN_DISTANCE, color='red', linestyle='--', linewidth=0.8, alpha=0.6)
    ax_save_dist.axhline(MIN_DISTANCE * WARNING_FACTOR, color='gold', linestyle='--', linewidth=0.8, alpha=0.6)
    ax_save_dist.plot(all_dist_times, all_dist_vals, color='red', linewidth=1.2)
    ax_save_dist.set_ylim(0, 2000)
    ax_save_dist.set_ylabel('Distance (mm)')
    ax_save_dist.set_xlabel('Time (seconds)')
    ax_save_dist.set_title('Eye Distance', loc = 'center', y = 1.02, fontsize = 11, fontweight = 'bold')

    ax_save_stats.axis('off')
    stats = (f"Posture - Good: {pctg:.0f}%   |   Warning: {pctw:.0f}%   |   "
             f"Bad: {pctb:.0f}%   |   Longest bad streak: {max_bad_duration:.1f}s   |   "
             f"Duration: {all_times[-1]:.0f}s")
    dist_stats = (f"Distance - Good: {dist_pctg:.0f}%   |  Warning: {dist_pctw:.0f}%  |  Bad: {dist_pctb:.0f}%  |  Longest bad streak: {dist_max_bad_duration:.1f}s")
    if session_wall_start is not None:
        elapsed = time.time() - session_wall_start
        dist_elapsed = (f"Elapsed - {elapsed:.0f}s") 
        ax_save_stats.text(0.5, 1.0, dist_elapsed, ha = 'center', va = 'center', fontsize=10, transform=ax_save_stats.transAxes)
                
    ax_save_stats.text(0.5, 0.65, stats, ha='center', va='center',
                       fontsize=10, transform=ax_save_stats.transAxes)
    ax_save_stats.text(0.5, 0.3, dist_stats, ha = 'center', va='center',
                       fontsize=10, transform=ax_save_stats.transAxes)
    fig_save.tight_layout()
    os.makedirs(SAVE_DIR, exist_ok=True)
    fname = os.path.join(SAVE_DIR, f"posture_{ts}.png")
    fig_save.savefig(fname, dpi=150)
    plt.close(fig_save)
    print(f"Graph saved: {fname}")

def on_close(event):
    ser.close()
    save_full_session()

fig.canvas.mpl_connect('close_event', on_close)

def update(frame):
    global total_samples, good_samples, warn_samples, bad_samples
    global bad_streak_start, max_bad_duration, session_start_ms
    global dist_total_samples, dist_good_samples, dist_warn_samples, dist_bad_samples
    global dist_bad_streak_start, dist_max_bad_duration, session_start_ms
    global last_raw_ms, ms_offset, session_wall_start

   
    while serial_bytes_waiting():
        try:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            if line.startswith('#') or ',' not in line:
                continue
            tag, ms_str, val_str = line.split(',', 2)
            ms = int(ms_str)
            val = float(val_str)
            
            if last_raw_ms is not None and ms < last_raw_ms:
                    ms_offset += last_raw_ms
            last_raw_ms = ms
            ms += ms_offset

            if session_start_ms is None:
                session_start_ms = ms

            t = (ms - session_start_ms) / 1000.0
            if tag == 'P':
                all_times.append(t)
                all_tilts.append(val)

                live_times.append(t)
                live_tilts.append(val)
                while live_times and (t - live_times[0]) > LIVE_WINDOW_SEC:
                    live_times.popleft()
                    live_tilts.popleft()

                total_samples += 1
                if val <= GOOD_DEG:
                    good_samples += 1
                    bad_streak_start = None
                elif val < BAD_DEG:
                    warn_samples += 1
                    bad_streak_start = None
                else:
                    bad_samples += 1
                    if bad_streak_start is None:
                        bad_streak_start = t
                    max_bad_duration = max(max_bad_duration, t - bad_streak_start)
            elif tag == 'D':
                all_dist_times.append(t)
                all_dist_vals.append(val)

                live_dist_times.append(t)
                live_dist_vals.append(val)
                while live_dist_times and (t - live_dist_times[0]) > LIVE_WINDOW_SEC:
                    live_dist_times.popleft()
                    live_dist_vals.popleft()
                dist_total_samples += 1
                if val >= MIN_DISTANCE * WARNING_FACTOR:
                    dist_good_samples += 1
                    dist_bad_streak_start = None
                elif val >= MIN_DISTANCE:
                    dist_warn_samples += 1
                    dist_bad_streak_start = None	
                else:
                    dist_bad_samples += 1

                    if dist_bad_streak_start is None:
                        dist_bad_streak_start = t
                    dist_max_bad_duration = max(dist_max_bad_duration, t - dist_bad_streak_start)
        except Exception:
            pass

    ax.clear()

    t_list = list(live_times)
    tilt_list = list(live_tilts)

    ax.axhspan(0, GOOD_DEG, alpha=0.12, color='green')
    ax.axhspan(GOOD_DEG, BAD_DEG, alpha=0.12, color='gold')
    ax.axhspan(BAD_DEG, 90, alpha=0.12, color='red')
    ax.axhline(GOOD_DEG, color='green', linestyle='--', linewidth=0.8, alpha=0.6)
    ax.axhline(BAD_DEG, color='red', linestyle='--', linewidth=0.8, alpha=0.6)

    if t_list:
        ax.plot(t_list, tilt_list, color='steelblue', linewidth=1.5)

    ax.set_ylim(0, 60)
    ax.set_ylabel('Tilt (degrees)')
    ax.set_xlabel('Time (seconds) — live view: last 60s')
    ax_dist.clear()
    dist_t_list = list(live_dist_times)
    dist_val_list = list(live_dist_vals)
    ax_dist.axhspan(0, MIN_DISTANCE, alpha = 0.12, color = 'red')
    ax_dist.axhspan(MIN_DISTANCE, MIN_DISTANCE * WARNING_FACTOR, alpha = 0.12, color = 'gold')
    ax_dist.axhspan(MIN_DISTANCE * WARNING_FACTOR, 2000, alpha=0.12, color = 'green')
    ax_dist.axhline(MIN_DISTANCE, color = 'red', linestyle='--', linewidth=0.8, alpha=0.6)
    ax_dist.axhline(MIN_DISTANCE * WARNING_FACTOR, color='gold', linestyle='--', linewidth=0.8, alpha=0.6)

    if dist_t_list:
        ax_dist.plot(dist_t_list, dist_val_list, color='red', linewidth=1.5)

    ax_dist.set_ylim(0, 2000)
    ax_dist.set_ylabel('Distance (millimeters)')
    ax_dist.set_title('Eye Distance', loc = 'center', y = 1.02, fontsize = 11, fontweight = 'bold')
    ax_dist.set_xlabel('Time (seconds) — live view: last 60s')
    ax_stats.clear()
    ax_stats.axis('off')
    if total_samples > 0:
        pctg = 100 * good_samples / total_samples
        pctw = 100 * warn_samples / total_samples
        pctb = 100 * bad_samples / total_samples
        stats = (f"Posture - Good: {pctg:.0f}%   |   Warning: {pctw:.0f}%   |   "
                 f"Bad: {pctb:.0f}%   |   Longest bad streak: {max_bad_duration:.1f}s")
        ax_stats.text(0.5, 0.65, stats, ha='center', va='center',
                      fontsize=10, transform=ax_stats.transAxes)
    if dist_total_samples > 0:
        dist_pctg = 100 * dist_good_samples / dist_total_samples
        dist_pctw = 100 * dist_warn_samples / dist_total_samples
        dist_pctb = 100 * dist_bad_samples / dist_total_samples
        dist_stats = (f"Distance - Good: {dist_pctg:.0f}%  |  Warning: {dist_pctw:.0f}%  |  Bad: {dist_pctb:.0f}%   |   Longest bad streak: {dist_max_bad_duration:.1f}s")
        ax_stats.text(0.5, 0.3, dist_stats, ha='center', va='center',
            fontsize=10, transform=ax_stats.transAxes)

    if session_wall_start is not None:
        elapsed = time.time() - session_wall_start
        dist_elapsed = (f"Elapsed - {elapsed:.0f}s") 
        ax_stats.text(0.5, 1.0, dist_elapsed, ha = 'center', va = 'center', fontsize=10, transform=ax_stats.transAxes)      
ani = animation.FuncAnimation(fig, update, interval=100, cache_frame_data=False)
plt.show()
