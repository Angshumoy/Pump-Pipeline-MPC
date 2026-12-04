import matlab.engine
import os

MODEL_DIR = os.path.expanduser(
    "~/Kai/MCS/mosektoolslinux64x86"
)

ORIGINAL = "ClosedLoop_MPC"
LIVE = "ClosedLoop_MPC_Live"

eng = None

try:
    print("\nStarting MATLAB Engine...")

    eng = matlab.engine.start_matlab()
    eng.cd(MODEL_DIR, nargout=0)

    eng.load_system(ORIGINAL, nargout=0)

    print("Creating independent live model...")

    eng.eval("""
    original = 'ClosedLoop_MPC';
    live = 'ClosedLoop_MPC_Live';

    % Close and remove any previous live copy
    if bdIsLoaded(live)
        close_system(live, 0);
    end

    if exist([live '.slx'], 'file')
        delete([live '.slx']);
    end

    % Copy original model
    save_system(original, [live '.slx']);

    % Set initial live demand
    assignin('base', 'Qd_live', 0.001);

    % Original demand block
    oldBlock = [live '/Step'];

    % Capture its output connections
    oldPorts = get_param(oldBlock, 'PortHandles');
    oldLine = get_param(oldPorts.Outport(1), 'Line');

    destinations = get_param(oldLine, 'DstPortHandle');

    % Preserve original block position
    oldPosition = get_param(oldBlock, 'Position');

    % Remove original demand source
    delete_line(oldLine);
    delete_block(oldBlock);

    % Add controllable Constant block
    newBlock = [live '/Demand_Input'];

    add_block( ...
        'simulink/Sources/Constant', ...
        newBlock, ...
        'Position', oldPosition, ...
        'Value', 'Qd_live', ...
        'SampleTime', '0' ...
    );

    % Reconnect every original destination
    newPorts = get_param(newBlock, 'PortHandles');

    for k = 1:length(destinations)

        add_line( ...
            live, ...
            newPorts.Outport(1), ...
            destinations(k), ...
            'autorouting', 'on' ...
        );

    end

    % Configure model
    set_param(live, ...
        'StopTime', '40', ...
        'SimulationMode', 'normal');

    save_system(live);

    fprintf('\\nLive demand source created successfully.\\n');

    fprintf('Demand variable: Qd_live\\n');
    fprintf('Initial demand:  %.4f L/s\\n', ...
        evalin('base', 'Qd_live') * 1000);

    fprintf('\\nDemand destinations preserved: %d\\n', ...
        length(destinations));

    """, nargout=0)

    print("\nLIVE MODEL CREATED SUCCESSFULLY!")

except Exception as error:

    print("\nERROR:", error)
    raise

finally:

    if eng is not None:
        eng.quit()

    print("\nMATLAB Engine closed.")