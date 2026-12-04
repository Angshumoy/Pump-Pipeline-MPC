import matlab.engine
import os

MODEL_DIR = os.path.expanduser(
    "~/Kai/MCS/mosektoolslinux64x86"
)

print("Starting MATLAB...")
eng = matlab.engine.start_matlab()

try:
    eng.cd(MODEL_DIR, nargout=0)

    print("Loading ClosedLoop_MPC.slx...")

    eng.load_system("ClosedLoop_MPC", nargout=0)

    print("\nMODEL LOADED SUCCESSFULLY!")

    print("Model:", eng.get_param(
        "ClosedLoop_MPC", "Name"
    ))

    print("Stop Time:", eng.get_param(
        "ClosedLoop_MPC", "StopTime"
    ))

    print("Solver:", eng.get_param(
        "ClosedLoop_MPC", "Solver"
    ))

    print("\nModel is ready.")

    eng.close_system("ClosedLoop_MPC", 0, nargout=0)

finally:
    eng.quit()