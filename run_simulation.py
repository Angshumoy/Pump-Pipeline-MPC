import matlab.engine
import numpy as np
import os
import time

# ============================================================
# CONFIGURATION
# ============================================================

MODEL_DIR = os.path.expanduser(
    "~/Kai/MCS/mosektoolslinux64x86"
)

MODEL = "ClosedLoop_MPC"
LOGGED_MODEL = "ClosedLoop_MPC_Logged"

CSV_FILE = os.path.join(
    MODEL_DIR, "simulation_results.csv"
)


# ============================================================
# HELPER FUNCTION
# ============================================================

def matlab_array(eng, name):
    return np.asarray(
        eng.workspace[name],
        dtype=float
    ).reshape(-1)


# ============================================================
# MAIN SIMULATION
# ============================================================

eng = None

try:
    print("=" * 55)
    print("       PUMP-PIPELINE MPC SIMULATION")
    print("=" * 55)

    # --------------------------------------------------------
    # 1. Start MATLAB Engine
    # --------------------------------------------------------

    print("\n[1] Starting MATLAB Engine...")

    eng = matlab.engine.start_matlab()

    eng.cd(MODEL_DIR, nargout=0)
    eng.addpath(MODEL_DIR, nargout=0)

    print("MATLAB connected:", eng.version())

    # --------------------------------------------------------
    # 2. Initialise MPC
    # --------------------------------------------------------

    print("\n[2] Initialising MPC...")

    eng.run(
        "MPC_Model_Development.m",
        nargout=0
    )

    eng.run(
        "Scaled_MPC_Model_Development.m",
        nargout=0
    )

    eng.eval("clear MPC_Step", nargout=0)

    # --------------------------------------------------------
    # 3. Load original Simulink model
    # --------------------------------------------------------

    print("\n[3] Loading Simulink model...")

    eng.load_system(MODEL, nargout=0)

    # --------------------------------------------------------
    # 4. Create instrumented model copy
    # --------------------------------------------------------

    print("\n[4] Preparing signal logging...")

    eng.eval("""
    model = 'ClosedLoop_MPC';
    logged = 'ClosedLoop_MPC_Logged';

    % Close previously loaded instrumented model
    if bdIsLoaded(logged)
        close_system(logged, 0);
    end

    % Delete previous instrumented model file
    if exist([logged '.slx'], 'file')
        delete([logged '.slx']);
    end

    % Create a separate copy
    save_system(model, [logged '.slx']);

    % Signal sources and corresponding logger variables
    sources = {
        'Integrator',       'P_signal';
        'Integrator1',      'Q_signal';
        'Step',             'Qd_signal';
        'MATLAB Function1', 'N_signal'
    };

    % Add To Workspace blocks
    for k = 1:size(sources,1)

        source = sources{k,1};
        variable = sources{k,2};

        sink = [logged '/' variable];

        add_block( ...
            'simulink/Sinks/To Workspace', ...
            sink, ...
            'VariableName', variable, ...
            'SaveFormat', 'Timeseries' ...
        );

        add_line( ...
            logged, ...
            [source '/1'], ...
            [variable '/1'], ...
            'autorouting', 'on' ...
        );

        fprintf('Logger added: %s\\n', variable);

    end

    set_param(logged, ...
        'ReturnWorkspaceOutputs', 'on');

    save_system(logged);
    """, nargout=0)

    # --------------------------------------------------------
    # 5. Run simulation
    # --------------------------------------------------------

    print("\n[5] Running simulation...")

    start = time.time()

    eng.eval(
        "simOut = sim('ClosedLoop_MPC_Logged');",
        nargout=0
    )

    elapsed = time.time() - start

    print(
        f"Simulation completed in {elapsed:.2f} seconds."
    )

    # --------------------------------------------------------
    # 6. Extract timeseries inside MATLAB
    # --------------------------------------------------------

    print("\n[6] Extracting simulation signals...")

    eng.eval("""
    Q_ts = simOut.get('Q_signal');
    P_ts = simOut.get('P_signal');
    Qd_ts = simOut.get('Qd_signal');
    N_ts = simOut.get('N_signal');

    % Extract time vectors
    t_q = Q_ts.Time(:);
    t_p = P_ts.Time(:);
    t_d = Qd_ts.Time(:);
    t_n = N_ts.Time(:);

    % Extract signal data
    q_data = squeeze(Q_ts.Data);
    p_data = squeeze(P_ts.Data);
    qd_data = squeeze(Qd_ts.Data);
    n_data = squeeze(N_ts.Data);
    """, nargout=0)

    # --------------------------------------------------------
    # 7. Transfer MATLAB arrays to Python
    # --------------------------------------------------------

    print("\n[7] Transferring data to Python...")

    t_q = matlab_array(eng, "t_q")
    Q = matlab_array(eng, "q_data")

    t_p = matlab_array(eng, "t_p")
    P = matlab_array(eng, "p_data")

    t_d = matlab_array(eng, "t_d")
    Qd = matlab_array(eng, "qd_data")

    t_n = matlab_array(eng, "t_n")
    N = matlab_array(eng, "n_data")

    # --------------------------------------------------------
    # 8. Validate signal mapping
    # --------------------------------------------------------

    print("\nSignal sanity check:")

    print(
        f"Initial pressure: {P[0]:.2f} Pa"
    )

    print(
        f"Initial flow:     {Q[0]:.6f} m3/s"
    )

    assert 100000 < P[0] < 300000, (
        "Pressure mapping incorrect!"
    )

    assert 0.0001 < Q[0] < 0.01, (
        "Flow mapping incorrect!"
    )

    print("Signal mapping verified!")

    # --------------------------------------------------------
    # 9. Align signals to common time base
    # --------------------------------------------------------

    print("\n[8] Aligning signals...")

    time_data = t_p

    # Interpolate flow and demand
    flow = np.interp(
        time_data,
        t_q,
        Q
    )

    pressure = P

    demand = np.interp(
        time_data,
        t_d,
        Qd
    )

    # Pump command: Zero-order hold
    indices = np.searchsorted(
        t_n,
        time_data,
        side="right"
    ) - 1

    indices = np.clip(
        indices,
        0,
        len(N) - 1
    )

    pump = N[indices]

    # --------------------------------------------------------
    # 10. Validate simulation data
    # --------------------------------------------------------

    print("\n[9] Validating simulation data...")

    assert len(time_data) == len(pressure)
    assert len(time_data) == len(flow)
    assert len(time_data) == len(demand)
    assert len(time_data) == len(pump)

    assert all(
        np.all(np.isfinite(signal))
        for signal in [time_data, pressure, flow, demand, pump]
    )

    assert np.all(np.diff(time_data) >= 0), (
        "Time vector is not monotonically increasing!"
    )

    print("All signal validations passed!")

    # --------------------------------------------------------
    # 11. Convert units and construct dataset
    # --------------------------------------------------------

    results = np.column_stack((
        time_data,
        pressure / 1000,
        flow * 1000,
        demand * 1000,
        pump
    ))

    # --------------------------------------------------------
    # 12. Export CSV
    # --------------------------------------------------------

    print("\n[10] Exporting CSV...")

    np.savetxt(
        CSV_FILE,
        results,
        delimiter=",",
        header=(
            "Time_s,"
            "Pressure_kPa,"
            "Flow_Lps,"
            "Demand_Lps,"
            "Pump_Command"
        ),
        comments=""
    )

    # --------------------------------------------------------
    # 13. Display simulation results
    # --------------------------------------------------------

    print("\n" + "=" * 55)
    print("             SIMULATION RESULTS")
    print("=" * 55)

    print(
        f"Samples             : {len(time_data)}"
    )

    print(
        f"Simulation duration : {time_data[-1]:.2f} s"
    )

    print(
        f"Final pressure      : "
        f"{pressure[-1] / 1000:.4f} kPa"
    )

    print(
        f"Final flow          : "
        f"{flow[-1] * 1000:.4f} L/s"
    )

    print(
        f"Final demand        : "
        f"{demand[-1] * 1000:.4f} L/s"
    )

    print(
        f"Final pump command  : "
        f"{pump[-1]:.4f}"
    )

    print("\nCSV saved successfully:")
    print(CSV_FILE)

    print("\n" + "=" * 55)
    print("SIMULATION PIPELINE SUCCESSFUL!")
    print("=" * 55)

except Exception as error:

    print("\nERROR:", error)
    raise

finally:

    if eng is not None:
        try:
            eng.quit()
        except Exception:
            pass

    print("\nMATLAB Engine closed.")