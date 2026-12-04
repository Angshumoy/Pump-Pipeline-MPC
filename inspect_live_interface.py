import matlab.engine
import os

MODEL_DIR = os.path.expanduser(
    "~/Kai/MCS/mosektoolslinux64x86"
)

eng = matlab.engine.start_matlab()

try:
    eng.cd(MODEL_DIR, nargout=0)

    print("\nLoading Simulink model...")
    eng.load_system("ClosedLoop_MPC", nargout=0)

    print("\n========== MODEL BLOCKS ==========")

    blocks = eng.find_system(
        "ClosedLoop_MPC",
        "SearchDepth", 1,
        "Type", "Block",
        nargout=1
    )

    for block in blocks:
        print(block)

    print("\n========== DEMAND STEP PARAMETERS ==========")

    step = "ClosedLoop_MPC/Step"

    for parameter in [
        "Time",
        "Before",
        "After",
        "SampleTime"
    ]:
        try:
            value = eng.get_param(
                step, parameter, nargout=1
            )
            print(f"{parameter}: {value}")
        except Exception:
            pass

    print("\n========== MPC CONTROLLER ==========")

    controller = "ClosedLoop_MPC/MATLAB Function1"

    try:
        script = eng.get_param(
            controller, "Script", nargout=1
        )
        print(script)
    except Exception as error:
        print("Could not retrieve controller:", error)

    print("\n========== MODEL CONFIGURATION ==========")

    for parameter in [
        "StopTime",
        "Solver",
        "FixedStep",
        "SimulationMode"
    ]:
        try:
            value = eng.get_param(
                "ClosedLoop_MPC", parameter, nargout=1
            )
            print(f"{parameter}: {value}")
        except Exception:
            pass

finally:
    eng.quit()