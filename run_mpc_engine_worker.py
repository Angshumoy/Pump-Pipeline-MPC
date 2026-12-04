#!/usr/bin/env python3
"""Isolated MATLAB Engine process for the Pump-Pipeline MPC dashboard."""
import json
import os
import sys
import traceback
from pathlib import Path

import numpy as np
import matlab.engine


def main():
    if len(sys.argv) != 4:
        raise SystemExit(
            "Usage: run_mpc_engine_worker.py PROJECT_DIR DEMAND_LPS OUTPUT_JSON"
        )

    project_dir = Path(sys.argv[1]).resolve()
    demand_lps = float(sys.argv[2])
    output_json = Path(sys.argv[3]).resolve()

    if not 0.5 <= demand_lps <= 1.5:
        raise ValueError("Demand must be between 0.5 and 1.5 L/s.")

    eng = None
    try:
        eng = matlab.engine.start_matlab()
        eng.cd(str(project_dir), nargout=0)

        eng.eval("run('MPC_Model_Development.m');", nargout=0)
        eng.eval("run('Scaled_MPC_Model_Development.m');", nargout=0)
        eng.eval("load_system('ClosedLoop_MPC_Live');", nargout=0)
        eng.eval(
            f"assignin('base','Qd_live',{demand_lps / 1000.0:.12g});",
            nargout=0,
        )

        eng.eval(r"""
            mdl = 'ClosedLoop_MPC_Live';
            taps = {
                'Integrator',       'P_signal',  [1080 100 1160 130];
                'Integrator1',      'Q_signal',  [1080 160 1160 190];
                'Demand_Input',     'Qd_signal', [1080 220 1160 250];
                'MATLAB Function1', 'N_signal',  [1080 280 1160 310]
            };

            for k = 1:size(taps,1)
                sink = [mdl '/' taps{k,2} '_Log'];
                if getSimulinkBlockHandle(sink) == -1
                    add_block('simulink/Sinks/To Workspace', sink, ...
                        'VariableName', taps{k,2}, ...
                        'SaveFormat', 'Timeseries', ...
                        'Position', taps{k,3});
                    src = [mdl '/' taps{k,1}];
                    ph = get_param(src,'PortHandles');
                    sh = get_param(sink,'PortHandles');
                    add_line(mdl, ph.Outport(1), sh.Inport(1), ...
                        'autorouting','on');
                end
            end

            set_param(mdl,'StopTime','40');
            simOut = sim(mdl,'ReturnWorkspaceOutputs','on');

            loggedNames = simOut.who;
            requiredNames = {'P_signal','Q_signal','Qd_signal','N_signal'};
            missingNames = requiredNames(~ismember(requiredNames, loggedNames));
            if ~isempty(missingNames)
                error('MPCDashboard:MissingLogs', ...
                    'Missing Simulink logs: %s', strjoin(missingNames, ', '));
            end

            pTS  = simOut.get('P_signal');
            qTS  = simOut.get('Q_signal');
            qdTS = simOut.get('Qd_signal');
            nTS  = simOut.get('N_signal');

            t_data = pTS.Time(:);
            p_data = squeeze(pTS.Data);
            q_data = squeeze(qTS.Data);
            qd_data = squeeze(qdTS.Data);
            n_data = squeeze(nTS.Data);

            p_data = p_data(:) ./ 1000;
            q_data = q_data(:) .* 1000;
            qd_data = qd_data(:) .* 1000;
            n_data = n_data(:);
        """, nargout=0)

        arrays = {
            "Time_s": np.asarray(eng.workspace["t_data"], dtype=float).reshape(-1),
            "Pressure_kPa": np.asarray(eng.workspace["p_data"], dtype=float).reshape(-1),
            "Flow_Lps": np.asarray(eng.workspace["q_data"], dtype=float).reshape(-1),
            "Demand_Lps": np.asarray(eng.workspace["qd_data"], dtype=float).reshape(-1),
            "Pump_Command": np.asarray(eng.workspace["n_data"], dtype=float).reshape(-1),
        }
        n = min(len(v) for v in arrays.values())
        if n < 2:
            raise RuntimeError("Simulink returned fewer than two samples.")

        serializable = {k: v[:n].tolist() for k, v in arrays.items()}
        output_json.write_text(json.dumps(serializable), encoding="utf-8")
    finally:
        if eng is not None:
            try:
                eng.quit()
            except Exception:
                pass


if __name__ == "__main__":
    try:
        main()
    except Exception:
        traceback.print_exc()
        raise
