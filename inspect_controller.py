import matlab.engine
import os

# ============================================================
# CONFIGURATION
# ============================================================

MODEL_DIR = os.path.expanduser(
    "~/Kai/MCS/mosektoolslinux64x86"
)

MODEL = "ClosedLoop_MPC"

eng = None

try:
    print("=" * 60)
    print("       SIMULINK LIVE INTERFACE INSPECTION")
    print("=" * 60)

    # Start MATLAB
    eng = matlab.engine.start_matlab()
    eng.cd(MODEL_DIR, nargout=0)

    print("\nLoading Simulink model...")
    eng.load_system(MODEL, nargout=0)

    # ========================================================
    # MATLAB INSPECTION SCRIPT
    # ========================================================

    eng.eval("""
    model = 'ClosedLoop_MPC';

    rt = sfroot;

    % ========================================================
    % 1. MPC CONTROLLER CODE
    % ========================================================

    controller = [model '/MATLAB Function1'];

    charts = rt.find( ...
        '-isa', 'Stateflow.EMChart', ...
        'Path', controller ...
    );

    fprintf('\\n========== MPC CONTROLLER CODE ==========\\n');

    if isempty(charts)
        disp('No Stateflow.EMChart found.');
    else
        disp(charts(1).Script);
    end

    % ========================================================
    % 2. NONLINEAR HYDRAULIC PLANT CODE
    % ========================================================

    plant = [model '/MATLAB Function'];

    charts_plant = rt.find( ...
        '-isa', 'Stateflow.EMChart', ...
        'Path', plant ...
    );

    fprintf('\\n========== HYDRAULIC PLANT CODE ==========\\n');

    if isempty(charts_plant)
        disp('No Stateflow.EMChart found.');
    else
        disp(charts_plant(1).Script);
    end

    % ========================================================
    % 3. BLOCK CONNECTIONS
    % ========================================================

    fprintf('\\n========== BLOCK CONNECTIONS ==========\\n');

    blocks = {
        'Step';
        'Integrator';
        'Integrator1';
        'MATLAB Function';
        'MATLAB Function1';
        'Unit Delay';
        'Zero-Order Hold';
        'Zero-Order Hold1';
        'Zero-Order Hold2'
    };

    for k = 1:length(blocks)

        block = [model '/' blocks{k}];

        fprintf('\\n--- %s ---\\n', blocks{k});

        ph = get_param(block, 'PortHandles');

        % ----------------------------------------------------
        % INPUT CONNECTIONS
        % ----------------------------------------------------

        for j = 1:length(ph.Inport)

            line = get_param(ph.Inport(j), 'Line');

            if line == -1
                continue;
            end

            source = get_param(line, 'SrcBlock');

            if isnumeric(source)
                source = getfullname(source);
            end

            fprintf('IN  <- %s\\n', char(source));

        end

        % ----------------------------------------------------
        % OUTPUT CONNECTIONS
        % ----------------------------------------------------

        for j = 1:length(ph.Outport)

            lines = get_param(ph.Outport(j), 'Line');

            if ~isnumeric(lines)
                lines = lines(:);
            end

            for m = 1:numel(lines)

                if lines(m) == -1
                    continue;
                end

                destinations = get_param( ...
                    lines(m), 'DstBlock');

                if isnumeric(destinations)

                    for n = 1:numel(destinations)

                        fprintf('OUT -> %s\\n', ...
                            getfullname(destinations(n)));

                    end

                elseif iscell(destinations)

                    for n = 1:numel(destinations)

                        fprintf('OUT -> %s\\n', ...
                            char(destinations{n}));

                    end

                else

                    fprintf('OUT -> %s\\n', ...
                        char(destinations));

                end

            end
        end
    end

    % ========================================================
    % 4. DEMAND INPUT CONFIGURATION
    % ========================================================

    fprintf('\\n========== DEMAND INPUT ==========\\n');

    demand_block = [model '/Step'];

    parameters = {
        'Time';
        'Before';
        'After';
        'SampleTime'
    };

    for k = 1:length(parameters)

        try
            value = get_param( ...
                demand_block, parameters{k});

            fprintf('%s: %s\\n', ...
                parameters{k}, char(value));

        catch
        end
    end

    % ========================================================
    % 5. SIMULATION CONFIGURATION
    % ========================================================

    fprintf('\\n========== MODEL CONFIGURATION ==========\\n');

    parameters = {
        'StopTime';
        'Solver';
        'FixedStep';
        'SimulationMode'
    };

    for k = 1:length(parameters)

        try
            value = get_param(model, parameters{k});

            fprintf('%s: %s\\n', ...
                parameters{k}, char(value));

        catch
        end
    end

    """, nargout=0)

    print("\n" + "=" * 60)
    print("INSPECTION COMPLETED")
    print("=" * 60)

except Exception as error:

    print("\nINSPECTION ERROR:", error)
    raise

finally:

    if eng is not None:
        eng.quit()

    print("\nMATLAB Engine closed.")