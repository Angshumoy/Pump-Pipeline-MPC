import matlab.engine
import os

MODEL_DIR = os.path.expanduser(
    "~/Kai/MCS/mosektoolslinux64x86"
)

eng = matlab.engine.start_matlab()

try:
    eng.cd(MODEL_DIR, nargout=0)
    eng.addpath(MODEL_DIR, nargout=0)

    # Initialise model parameters
    eng.run("MPC_Model_Development.m", nargout=0)
    eng.run("Scaled_MPC_Model_Development.m", nargout=0)

    # Load model
    eng.load_system("ClosedLoop_MPC", nargout=0)

    print("\n--- SIMULINK CONFIGURATION ---")

    for param in [
        "Solver",
        "FixedStep",
        "StopTime",
        "SignalLogging",
        "SignalLoggingName",
        "SaveOutput",
        "SaveTime",
        "SaveFormat",
        "ReturnWorkspaceOutputs"
    ]:
        try:
            value = eng.get_param("ClosedLoop_MPC", param)
            print(f"{param}: {value}")
        except Exception:
            pass

    print("\n--- MODEL BLOCKS ---")

    blocks = eng.find_system(
        "ClosedLoop_MPC",
        "Type", "Block"
    )

    for block in blocks:
        print(block)

    print("\nInspection completed!")

finally:
    eng.quit()