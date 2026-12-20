"""
00_run_all.py
Runs all scripts in order (13 makes the GIF; for the HD video run 13 alone with --hq). Figures go to figures/, numbers go to results/.
"""
import subprocess, sys, os

os.environ.setdefault("MPLBACKEND", "Agg")      # no windows, only save the figures
scripts = ["01_frames_and_com.py", "02_leg_length_study.py", "03_leg_dh_fk.py", "04_leg_ik.py",
           "05_jacobian_forces.py", "06_gait_stability.py", "07_foot_trajectory.py",
           "08_torque_check.py", "09_servo_control.py", "10_verification_matrix.py",
           "11_velocity_acceleration.py", "12_dynamics.py",
           "13_walking_animation.py"]
for s in scripts:
    print("\n" + "=" * 70 + f"\n{s}\n" + "=" * 70)
    subprocess.run([sys.executable, s], check=True)
