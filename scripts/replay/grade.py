#!/usr/bin/env python3
"""Grade a replay run against the flight-controller log, the same way as the original flight.
usage (from the replay working folder): grade.py <run_name> <tN>     (e.g. grade.py base_t3 t3)
env ANALYSIS_DIR: folder with the original tN_*.npz files (default ../analysis)
Builds runs/<run>/<tN>r_{bag,log}.npz (replay pose + the original camera IMU and FC log),
runs analyze_flight.py, and prints the horizontal error profile next to the original flight."""
import sys, os, glob, sqlite3, shutil, subprocess, numpy as np
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import PoseWithCovarianceStamped

run, n = sys.argv[1], sys.argv[2]
HERE = os.path.dirname(os.path.abspath(__file__))
A = os.environ.get("ANALYSIS_DIR", os.path.join(os.getcwd(), "..", "analysis"))   # holds tN_bag.npz, tN_log.npz, tN_series.npz
D = os.path.join(os.getcwd(), "runs", run); tag = n + "r"
import rosbag2_py
rd = rosbag2_py.SequentialReader()
sid = "mcap" if glob.glob(os.path.join(D, "out", "*.mcap")) else "sqlite3"
rd.open(rosbag2_py.StorageOptions(uri=os.path.join(D, "out"), storage_id=sid), rosbag2_py.ConverterOptions("", ""))
rd.set_filter(rosbag2_py.StorageFilter(topics=["/ov_msckf/poseimu"]))
P = []
while rd.has_next():
    _, d, rx = rd.read_next()
    m = deserialize_message(d, PoseWithCovarianceStamped); p, q, c = m.pose.pose.position, m.pose.pose.orientation, m.pose.covariance
    P.append([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, rx * 1e-9, p.x, p.y, p.z, q.x, q.y, q.z, q.w, c[0], c[7], c[14]])
orig = np.load(os.path.join(A, f"{n}_bag.npz"))
np.savez(os.path.join(D, f"{tag}_bag.npz"), pose=np.array(P), imu=orig["imu"], img_rx=orig["img_rx"])
shutil.copy(os.path.join(A, f"{n}_log.npz"), os.path.join(D, f"{tag}_log.npz"))
subprocess.run([sys.executable, os.path.join(HERE, "..", "analysis", "analyze_flight.py"), tag],
               cwd=D, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True)

def prof(path):
    S = np.load(path); t, e = S["t"], S["err_xyz"]; return t, np.hypot(e[:, 0], e[:, 1])
to, eo = prof(os.path.join(A, f"{n}_series.npz")); tr, er = prof(os.path.join(D, f"{tag}_series.npz"))
print(f"{run}: {len(P)} poses; replay covers {tr[0]:.1f}..{tr[-1]:.1f} s after take-off")
print(" t (s)  original  replay   (horizontal error, m)")
for s in [10, 20, 30, 40, 45, 48, 50, 52, 54, 56, 60, 70, 80]:
    if s <= min(to[-1], tr[-1]): print(f"  {s:3d}   {np.interp(s,to,eo):6.1f}   {np.interp(s,tr,er):6.1f}")
print(f"  end   {eo[-1]:6.1f}   {er[-1]:6.1f}")
